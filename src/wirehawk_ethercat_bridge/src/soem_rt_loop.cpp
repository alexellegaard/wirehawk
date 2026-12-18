// soem_rt_loop.cpp — the realtime SOEM CSP loop, run in its own thread.
// Lifted from the standalone a6_csp_rt.c, generalized to N motors, and driven
// by the BridgeData struct instead of printf + a hardcoded sine sweep.
//
// This thread must NOT call any ROS2 API. It reads/writes BridgeData under a
// brief mutex (few-byte copies) and does nothing else but the EtherCAT cycle.

#include "wirehawk_ethercat_bridge/bridge.hpp"

extern "C" {
#include "soem/soem.h"
}

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <mutex>
#include <signal.h>
#include <time.h>
#include <sched.h>
#include <sys/mman.h>

namespace wirehawk_bridge {

// ---- A6-EC predefined PDO layout (0x1701 / 0x1B01) ----
struct A6_RxPDO {
    uint16_t control_word;   // 0x6040
    int16_t  target_torque;  // 0x6071 (CST target torque, 0.1% rated)
} __attribute__((packed));   // 4 bytes (0x1701 remapped)

struct A6_TxPDO {
    uint16_t error_code;       // 0x603F
    uint16_t status_word;      // 0x6041
    int32_t  position_actual;  // 0x6064
    int16_t  torque_actual;    // 0x6077
    int32_t  following_error;  // 0x60F4
    uint16_t touch_status;     // 0x60B9
    int32_t  touch_pos1;       // 0x60BA
    int32_t  touch_pos2;       // 0x60BC
    uint32_t digital_inputs;   // 0x60FD
} __attribute__((packed));     // 28 bytes

static_assert(sizeof(A6_RxPDO) == 4, "RxPDO must be 4 bytes");
static_assert(sizeof(A6_TxPDO) == 28, "TxPDO must be 28 bytes");

// File-scope config/context, shared by the PO2SO hook and the loop.
static Config        g_cfg;
static ecx_contextt  g_ctx;

// ---- Pre-OP -> Safe-OP hook (per slave): CSP mode + SM-sync + arm DC SYNC0 ----
static int a6_setup(ecx_contextt* context, uint16_t slave)
{
    int8_t   mode      = 10;  // 10 = CST (cyclic torque mode)
    uint16_t sync_mode = 2;   // 2 = DC Sync0
    uint32_t cycle_ns  = (uint32_t)g_cfg.cycle_ns;

    if (ecx_SDOwrite(context, slave, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTSAFE) > 0)
        printf("RT: slave %d CST mode (0x6060=10) OK\n", slave);
    else
        printf("RT: slave %d FAILED CST mode\n", slave);

    // Drive-side torque clamp: 0x60E0 (positive) / 0x60E1 (negative) = max_torque.
    // In CST the drive applies the commanded torque, so this is a HARDWARE backstop
    // on top of the bridge's own clamp — even a wrong command can't exceed it.
    if (g_cfg.max_torque > 0) {
        int16_t tqlim = g_cfg.max_torque;
        ecx_SDOwrite(context, slave, 0x60E0, 0, FALSE, sizeof(tqlim), &tqlim, EC_TIMEOUTSAFE);
        ecx_SDOwrite(context, slave, 0x60E1, 0, FALSE, sizeof(tqlim), &tqlim, EC_TIMEOUTSAFE);
        printf("RT: slave %d torque limit 0x60E0/0x60E1 = %d\n", slave, (int)tqlim);
    }

    ecx_SDOwrite(context, slave, 0x1C32, 1,  FALSE, sizeof(sync_mode), &sync_mode, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C32, 2,  FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C32, 10, FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 1,  FALSE, sizeof(sync_mode), &sync_mode, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 2,  FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 10, FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);

    // Arm DC SYNC0 during the Pre-OP -> Safe-OP transition (the A6-EC validates
    // the DC config here and rejects one armed only after Safe-OP).
    ecx_dcsync0(context, slave, TRUE, g_cfg.cycle_ns, -97000000);
    return 1;
}

// ---- DC sync: PI controller aligning the loop to the slave's SYNC0 ----
static float  pgain = 0.00002f;
static float  igain = 0.00002f;
static int64_t syncoffset = 500000;

static void ec_sync(int64_t reftime, int64_t cycletime, int64_t* offsettime)
{
    static int64_t integral = 0;
    int64_t delta = (reftime - syncoffset) % cycletime;
    if (delta > (cycletime / 2))
        delta -= cycletime;
    integral += -delta;
    *offsettime = (int64_t)((-delta * pgain) + (integral * igain));
}

int soem_rt_loop(const Config& cfg, BridgeData* data)
{
    g_cfg = cfg;
    int wkc = 0;
    ec_groupt* grp;

    // ---- realtime setup (this thread) ----
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
        perror("mlockall (continuing)");
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(g_cfg.rt_cpu, &cpuset);
    if (sched_setaffinity(0, sizeof(cpuset), &cpuset) == -1)
        perror("sched_setaffinity (continuing)");
    struct sched_param sp{};
    sp.sched_priority = 80;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1)
        perror("sched_setscheduler (continuing)");

    // ---- SOEM init ----
    printf("RT: init on %s ...\n", g_cfg.interface.c_str());
    if (!ecx_init(&g_ctx, g_cfg.interface.c_str())) {
        printf("RT: no socket on %s\n", g_cfg.interface.c_str());
        data->running = false;
        return 1;
    }
    if (ecx_config_init(&g_ctx) <= 0) {
        printf("RT: no slaves found\n");
        ecx_close(&g_ctx);
        data->running = false;
        return 1;
    }
    int N = g_ctx.slavecount;
    printf("RT: %d slave(s)\n", N);
    if (N > MAX_MOTORS) {
        printf("RT: %d slaves exceeds MAX_MOTORS=%d\n", N, MAX_MOTORS);
        ecx_close(&g_ctx);
        data->running = false;
        return 1;
    }
    if (N != g_cfg.num_motors)
        printf("RT: WARNING config num_motors=%d but %d slave(s) found\n", g_cfg.num_motors, N);

    // ---- DC first (clock sync before the P->S transition), then map ----
    ecx_configdc(&g_ctx);
    osal_usleep(500000);

    // ---- RxPDO remap: 0x1701 -> [0x6040 control word + 0x6071 target torque] ----
    // VERIFY ON BENCH: if SOEM reads the PDO mapping from the ESI rather than the
    // slave, this SDO write won't change the IO map and the Obytes check below will
    // print a WARNING (O != 4). Fallback: use the ESI's 0x1702 mapping (carries
    // 0x6071) and adjust the struct to its actual layout.
    g_ctx.slavelist[0].state = EC_STATE_PRE_OP;
    ecx_writestate(&g_ctx, 0);
    ecx_statecheck(&g_ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
    for (int i = 1; i <= N; i++) {
        uint8_t  zero  = 0;
        uint32_t map1  = 0x60400010;   // control word, 16-bit
        uint32_t map2  = 0x60710010;   // target torque, 16-bit
        uint8_t  count = 2;
        ecx_SDOwrite(&g_ctx, i, 0x1701, 0, FALSE, sizeof(zero),  &zero,  EC_TIMEOUTSAFE);
        ecx_SDOwrite(&g_ctx, i, 0x1701, 1, FALSE, sizeof(map1),  &map1,  EC_TIMEOUTSAFE);
        ecx_SDOwrite(&g_ctx, i, 0x1701, 2, FALSE, sizeof(map2),  &map2,  EC_TIMEOUTSAFE);
        ecx_SDOwrite(&g_ctx, i, 0x1701, 0, FALSE, sizeof(count), &count, EC_TIMEOUTSAFE);
    }
    printf("RT: RxPDO 0x1701 remapped to [0x6040 + 0x6071] (4 bytes)\n");

    for (int i = 1; i <= N; i++)
        g_ctx.slavelist[i].PO2SOconfig = a6_setup;
    {
        uint8_t io_map[4096] = {0};
        ecx_config_map_group(&g_ctx, io_map, 0);
    }
    grp = g_ctx.grouplist;
    printf("RT: mapped O=%u I=%u bytes\n", (unsigned)grp->Obytes, (unsigned)grp->Ibytes);
    if (grp->Obytes != (uint32_t)(N * (int)sizeof(A6_RxPDO)) || grp->Ibytes != (uint32_t)(N * (int)sizeof(A6_TxPDO)))
        printf("RT: WARNING PDO sizes don't match structs (O %u vs %zu, I %u vs %zu)\n",
               (unsigned)grp->Obytes, N * sizeof(A6_RxPDO), (unsigned)grp->Ibytes, N * sizeof(A6_TxPDO));

    // Per-slave PDO pointers. Assumes identical drives (uniform 12/28-byte layout),
    // which holds for a chain of A6-EC drives of the same model.
    A6_RxPDO* rx[MAX_MOTORS];
    A6_TxPDO* tx[MAX_MOTORS];
    for (int i = 0; i < N; i++) {
        rx[i] = (A6_RxPDO*)(grp->outputs + i * sizeof(A6_RxPDO));
        tx[i] = (A6_TxPDO*)(grp->inputs  + i * sizeof(A6_TxPDO));
    }

    // ---- Safe-OP: vendor sync-mode + IRQ-loss threshold (per slave) ----
    for (int i = 1; i <= N; i++) {
        uint16_t sync_mode = 2;   // "Sync 2" (host jitter > 1us)
        ecx_SDOwrite(&g_ctx, i, 0x2013, 6,  FALSE, sizeof(sync_mode), &sync_mode, EC_TIMEOUTSAFE);
        uint16_t irq_thr = 10;    // relax the IRQ-loss threshold 5 -> 10
        ecx_SDOwrite(&g_ctx, i, 0x2013, 18, FALSE, sizeof(irq_thr), &irq_thr, EC_TIMEOUTSAFE);
        uint16_t sync_lost = 20;  // relax "Sync lost window" 8 -> 20 (max), the untried sibling of IRQ-loss
        ecx_SDOwrite(&g_ctx, i, 0x2013, 3,  FALSE, sizeof(sync_lost), &sync_lost, EC_TIMEOUTSAFE);
    }
    ecx_statecheck(&g_ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
    printf("RT: SAFE_OP reached\n");

    // ---- pre-charge cyclic frames ----
    ecx_send_processdata(&g_ctx);
    ecx_receive_processdata(&g_ctx, EC_TIMEOUTRET);
    for (int i = 0; i < N; i++) {
        rx[i]->target_torque = 0;
        rx[i]->control_word = 0x0000;
    }
    for (int k = 0; k < 50; k++) {
        ecx_send_processdata(&g_ctx);
        ecx_receive_processdata(&g_ctx, EC_TIMEOUTRET);
        osal_usleep(1000);
    }

    // ---- OPERATIONAL ----
    g_ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&g_ctx, 0);
    ecx_statecheck(&g_ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);
    printf("RT: OPERATIONAL reached\n");

    // ---- velocity-filter + watchdog state init ----
    bool fault_reset[MAX_MOTORS] = {false};
    // Watchdog latch: any trip (deflection / speed) disables all motors until restart.
    bool watchdog_tripped = false;
    // Velocity filter state: last raw position + filtered velocity (counts/s).
    int32_t last_pos[MAX_MOTORS];
    double  filt_vel[MAX_MOTORS];
    for (int i = 0; i < N; i++) {
        last_pos[i] = tx[i]->position_actual;
        filt_vel[i] = 0.0;
    }

    // ---- the RT loop (1 kHz, absolute deadline) ----
    int64_t toff = 0;
    int64_t total_cycles = 0, deadline_misses = 0, max_late_ns = 0;  // jitter monitor
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    next.tv_nsec = ((next.tv_nsec / 1000000) + 1) * 1000000;
    double dt = g_cfg.cycle_ns * 1e-9;

    printf("RT: entering %ld Hz CSP loop\n", (long)(1000000000L / g_cfg.cycle_ns));
    while (data->running.load()) {
        next.tv_nsec += g_cfg.cycle_ns + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        // jitter monitor: how late was this wakeup vs the intended deadline?
        {
            struct timespec woken;
            clock_gettime(CLOCK_MONOTONIC, &woken);
            int64_t woken_ns = (int64_t)woken.tv_sec * 1000000000LL + woken.tv_nsec;
            int64_t next_ns  = (int64_t)next.tv_sec  * 1000000000LL + next.tv_nsec;
            int64_t late_ns  = woken_ns - next_ns;
            if (late_ns > 0) {
                deadline_misses++;
                if (late_ns > max_late_ns) max_late_ns = late_ns;
            }
        }
        total_cycles++;
        if (total_cycles % 10000 == 0)   // every ~10 s
            printf("RT jitter: %lld late / %lld cycles (%.4f%%), max late %lld ns\n",
                   (long long)deadline_misses, (long long)total_cycles,
                   100.0 * (double)deadline_misses / (double)total_cycles,
                   (long long)max_late_ns);

        wkc = ecx_receive_processdata(&g_ctx, EC_TIMEOUTRET);
        if (wkc > 0)
            ec_sync(g_ctx.DCtime, g_cfg.cycle_ns, &toff);

        // read the commanded target + feedforward velocity + gravity (latest value, brief lock).
        int32_t target[MAX_MOTORS];
        double  target_vel[MAX_MOTORS];
        double  gravity[MAX_MOTORS];
        bool    jog = data->jog_active.load();
        {
            std::lock_guard<std::mutex> lk(data->mtx);
            for (int i = 0; i < N; i++) {
                if (jog) {
                    double v = data->jog_vel[i];   // counts/s
                    if (v != 0.0)
                        data->jog_target[i] += (int32_t)std::lround(v * dt);
                    target[i]     = data->jog_target[i];
                    target_vel[i] = v;
                    gravity[i]    = 0.0;   // no gravity comp during individual-motor jog
                } else {
                    target[i]     = data->target_position[i];
                    target_vel[i] = data->target_velocity[i];
                    gravity[i]    = data->gravity_torque[i];
                }
            }
        }

        bool all_enabled = true;
        for (int i = 0; i < N; i++) {
            uint16_t sw = tx[i]->status_word;
            uint16_t state = sw & 0x006F;

            // Watchdog latched: keep every motor disabled (voltage off).
            if (watchdog_tripped) {
                rx[i]->control_word = 0x0000;
                all_enabled = false;
                continue;
            }

            if (sw & 0x0008) {                       // fault -> toggle reset bit
                fault_reset[i] = !fault_reset[i];
                rx[i]->control_word = fault_reset[i] ? 0x0080 : 0x0000;
                all_enabled = false;
                continue;
            }
            if ((sw & 0x004F) == 0x0040) {           // switch on disabled -> shutdown
                rx[i]->control_word = 0x0006;
                all_enabled = false;
            } else if (state == 0x0021) {            // ready -> switch on
                rx[i]->control_word = 0x0007;
                all_enabled = false;
            } else if (state == 0x0023) {            // switched on -> enable
                rx[i]->control_word = 0x000F;
                last_pos[i] = tx[i]->position_actual;
                filt_vel[i] = 0.0;
                rx[i]->target_torque = 0;   // enable with zero torque (no jump)
                all_enabled = false;
            } else if (state == 0x0027) {            // operation enabled
                // velocity estimate: filtered encoder derivative
                double dp = (double)(tx[i]->position_actual - last_pos[i]);
                double inst_vel = dp / dt;
                filt_vel[i] += 0.1 * (inst_vel - filt_vel[i]);  // low-pass, alpha=0.1
                last_pos[i] = tx[i]->position_actual;

                double tau = 0.0;
                if (jog || data->target_valid.load()) {
                    // --- CST impedance law (counts space) ---
                    // tau = gravity + k*(target-actual) + c*(target_vel-actual_vel) + friction
                    tau = gravity[i]
                        + g_cfg.impedance_stiffness * (double)(target[i] - tx[i]->position_actual)
                        + g_cfg.impedance_damping  * (target_vel[i] - filt_vel[i])
                        + g_cfg.friction_coulomb * ((filt_vel[i] > 0.0) ? 1.0 : (filt_vel[i] < 0.0 ? -1.0 : 0.0))
                        + g_cfg.friction_viscous * filt_vel[i];

                    // Deflection watchdog: |target - actual| > max_deflection means the
                    // spring is over-stretched (over-load). Replaces the torque watchdog
                    // (which is meaningless in CST: 0x6077 ~= the command).
                    int64_t defl = (int64_t)target[i] - (int64_t)tx[i]->position_actual;
                    if (g_cfg.max_deflection > 0 &&
                        (defl > g_cfg.max_deflection || defl < -g_cfg.max_deflection)) {
                        watchdog_tripped = true;
                        printf("RT: WATCHDOG motor %d deflection %lld > %lld counts — DISABLING ALL MOTORS\n",
                               i, (long long)defl, (long long)g_cfg.max_deflection);
                    }
                }
                // Speed watchdog (always): a free motor (slack cable + torque) must not spin up.
                if (g_cfg.max_speed > 0 &&
                    (filt_vel[i] > g_cfg.max_speed || filt_vel[i] < -g_cfg.max_speed)) {
                    watchdog_tripped = true;
                    printf("RT: WATCHDOG motor %d velocity %.0f > %.0f counts/s — DISABLING ALL MOTORS\n",
                           i, filt_vel[i], g_cfg.max_speed);
                }
                // torque command clamp (the drive also clamps at 0x60E0/0x60E1)
                if (tau >  g_cfg.max_torque) tau =  g_cfg.max_torque;
                if (tau < -g_cfg.max_torque) tau = -g_cfg.max_torque;
                rx[i]->target_torque = (int16_t)llround(tau);
                rx[i]->control_word = 0x000F;
            } else {
                all_enabled = false;
            }
        }
        data->enabled = all_enabled;

        // write feedback to the struct (brief lock)
        {
            std::lock_guard<std::mutex> lk(data->mtx);
            for (int i = 0; i < N; i++) {
                // Publish the RAW encoder position + the target the impedance is
                // pulling toward. The ROS node converts raw <-> free span.
                data->actual_position[i] = tx[i]->position_actual;
                data->commanded_target[i] = target[i];
                data->actual_velocity[i] = filt_vel[i];
                data->actual_torque[i]   = tx[i]->torque_actual;
                data->status_word[i]     = tx[i]->status_word;
                data->error_code[i]      = tx[i]->error_code;
            }
        }

        ecx_send_processdata(&g_ctx);
    }

    // ---- shutdown: disable, walk state machine down OP -> Safe-OP -> Pre-OP -> INIT ----
    printf("RT: disabling ...\n");
    for (int i = 0; i < N; i++) rx[i]->control_word = 0x0007;
    ecx_send_processdata(&g_ctx);
    ecx_receive_processdata(&g_ctx, EC_TIMEOUTRET);
    osal_usleep(10000);
    for (int i = 0; i < N; i++) rx[i]->control_word = 0x0000;
    ecx_send_processdata(&g_ctx);
    ecx_receive_processdata(&g_ctx, EC_TIMEOUTRET);
    osal_usleep(10000);

    g_ctx.slavelist[0].state = EC_STATE_SAFE_OP;
    ecx_writestate(&g_ctx, 0);
    ecx_statecheck(&g_ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    g_ctx.slavelist[0].state = EC_STATE_PRE_OP;
    ecx_writestate(&g_ctx, 0);
    ecx_statecheck(&g_ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
    g_ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&g_ctx, 0);
    ecx_close(&g_ctx);
    printf("RT: done\n");
    return 0;
}

} // namespace wirehawk_bridge
