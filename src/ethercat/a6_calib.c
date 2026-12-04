/* a6_calib.c — mast-pair distance calibration: pull two tied cables taut and
 * read both encoders.
 *
 * Ties two masts' rope ends together, then winds ONE winch in until its cable
 * comes taut (torque threshold), so free_span_A + free_span_B = the straight
 * pulley-to-pulley distance. Prints the two raw 0x6064 positions; the Python
 * wrapper converts them to free-span metres via the spool model.
 *
 * Usage:
 *   sudo ./a6_calib <ifname> <slaveA> <slaveB> <torque> <speed> <pull> <windin_dir> [max_steps]
 *     slaveA, slaveB : 1-based slave indices of the tied pair (slave = mast#).
 *     torque         : |torque_actual| (0x6077, 0.1% rated; 1000=100%) that marks taut.
 *     speed          : wind-in step [counts/cycle] (pre-tension default 500 ~ 0.06 m/s).
 *     pull           : slave that winds in (0 = min(slaveA, slaveB)). The other holds.
 *     windin_dir     : +1 or -1; sign ADDED to target_position to wind IN (for
 *                      direction=-1 the drum winds in on NEGATIVE counts, so -1).
 *     max_steps      : safety cap on wind-in steps (0 = default ~2 m worth).
 *
 * Prints one line on success:
 *     RESULT <slaveA> <rawA> <slaveB> <rawB> <torqueA> <torqueB>
 * Exit code 0 on success, 1 on timeout/fault.
 */
#define _GNU_SOURCE

#include "soem/soem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <stdint.h>
#include <sched.h>
#include <sys/mman.h>
#include <math.h>

#define CYCLE_NS      4000000L   /* 4 ms = 250 Hz, matches the bridge */
#define ENCODER_RES   131072L
#define RT_CPU        3
#define MAX_MOTORS    4
#define MAX_ACCEL     50000.0    /* wind-in ramp [counts/s^2] = 0.38 rev/s^2, same as bridge max_accel */

typedef struct __attribute__((packed))
{
    uint16_t control_word;
    int32_t  target_position;
    uint16_t touch_probe;
    uint32_t physical_outputs;
} A6_RxPDO;

typedef struct __attribute__((packed))
{
    uint16_t error_code;
    uint16_t status_word;
    int32_t  position_actual;
    int16_t  torque_actual;
    int32_t  following_error;
    uint16_t touch_status;
    int32_t  touch_pos1;
    int32_t  touch_pos2;
    uint32_t digital_inputs;
} A6_TxPDO;

static ecx_contextt ctx;
static A6_RxPDO *rx[MAX_MOTORS];
static A6_TxPDO *tx[MAX_MOTORS];
static volatile int running = 1;

static void sighandler(int sig) { (void)sig; running = 0; }

static int a6_setup(ecx_contextt *context, uint16_t slave)
{
    int8_t   mode = 8;           /* CSP */
    uint16_t sync_mode = 2;
    uint32_t cycle_ns = CYCLE_NS;
    ecx_SDOwrite(context, slave, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C32, 1,  FALSE, sizeof(sync_mode), &sync_mode, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C32, 2,  FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C32, 10, FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 1,  FALSE, sizeof(sync_mode), &sync_mode, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 2,  FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 10, FALSE, sizeof(cycle_ns),  &cycle_ns,  EC_TIMEOUTSAFE);
    ecx_dcsync0(context, slave, TRUE, CYCLE_NS, -97000000);
    return 1;
}

static int exchange(void)
{
    ecx_send_processdata(&ctx);
    return ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
}

static float pgain = 0.00002f, igain = 0.00002f;
static int64 syncoffset = 500000;
static void ec_sync(int64 reftime, int64 cycletime, int64 *offsettime)
{
    static int64 integral = 0;
    int64 delta = (reftime - syncoffset) % cycletime;
    if (delta > (cycletime / 2)) delta -= cycletime;
    integral += -delta;
    *offsettime = (int64)((-delta * pgain) + (integral * igain));
}

/* Per-cycle drive enable handshake; returns 1 when the drive is enabled and
 * ready for a motion target. Identical to a6_demo. */
static int drive_ready(int m, int *enabled, int32_t *start_pos)
{
    uint16_t sw = tx[m]->status_word, state = sw & 0x006F;
    if (sw & 0x0008)
    {
        rx[m]->control_word = 0x0080;          /* hold fault reset steady */
        *enabled = 0;
        rx[m]->target_position = tx[m]->position_actual;
        return 0;
    }
    if (!*enabled)
    {
        rx[m]->target_position = tx[m]->position_actual;   /* pin: no jump on enable */
        if ((sw & 0x004F) == 0x0040)      rx[m]->control_word = 0x0006;
        else if (state == 0x0021)         rx[m]->control_word = 0x0007;
        else if (state == 0x0023)         rx[m]->control_word = 0x000F;
        else if (state == 0x0027)         { *enabled = 1; *start_pos = tx[m]->position_actual; rx[m]->control_word = 0x000F; }
        return 0;
    }
    return 1;
}

static void disable_all(int n)
{
    for (int m = 0; m < n; m++) rx[m]->control_word = 0x0007;
    exchange(); osal_usleep(10000);
    for (int m = 0; m < n; m++) rx[m]->control_word = 0x0000;
    exchange(); osal_usleep(10000);
}

static void shutdown(void)
{
    ctx.slavelist[0].state = EC_STATE_SAFE_OP; ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    ctx.slavelist[0].state = EC_STATE_PRE_OP; ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
    ctx.slavelist[0].state = EC_STATE_INIT; ecx_writestate(&ctx, 0);
    ecx_close(&ctx);
}

int main(int argc, char *argv[])
{
    if (argc < 8)
    {
        printf("Usage: sudo ./a6_calib <ifname> <slaveA> <slaveB> <torque> <speed> <pull> <windin_dir> [max_steps]\n");
        return 1;
    }
    const char *ifname   = argv[1];
    int slaveA = atoi(argv[2]);
    int slaveB = atoi(argv[3]);
    int torque = atoi(argv[4]);           /* 0.1% rated threshold */
    int speed  = atoi(argv[5]);           /* counts/cycle */
    int pull   = atoi(argv[6]);           /* 0 = min(slaveA,slaveB) */
    int windin_dir = atoi(argv[7]);       /* +1 or -1 */
    long max_steps = (argc >= 9) ? atol(argv[8]) : 0;
    if (max_steps <= 0) max_steps = (long)(2.0 / 0.063 * ENCODER_RES / speed);  /* ~2 m worth */
    if (pull == 0) pull = (slaveA < slaveB) ? slaveA : slaveB;
    if (windin_dir != 1 && windin_dir != -1) { printf("windin_dir must be +1 or -1\n"); return 1; }
    if (slaveA < 1 || slaveB < 1) { printf("slave indices are 1-based\n"); return 1; }

    signal(SIGINT, sighandler);
    setvbuf(stdout, NULL, _IONBF, 0);   /* flush every printf immediately so the RESULT shows before the hold */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) perror("mlockall (continuing)");
    cpu_set_t cpuset; CPU_ZERO(&cpuset); CPU_SET(RT_CPU, &cpuset);
    if (sched_setaffinity(0, sizeof(cpuset), &cpuset) == -1) perror("sched_setaffinity (continuing)");
    struct sched_param sp = { .sched_priority = 80 };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) perror("sched_setscheduler (continuing)");

    printf("Init on %s ... ", ifname);
    if (!ecx_init(&ctx, ifname)) { printf("no socket\n"); return 1; }
    if (ecx_config_init(&ctx) <= 0) { printf("no slaves\n"); ecx_close(&ctx); return 1; }
    printf("%d slave(s)\n", ctx.slavecount);
    int n = (ctx.slavecount > MAX_MOTORS) ? MAX_MOTORS : ctx.slavecount;
    if (slaveA > n || slaveB > n) { printf("slave index out of range (1..%d)\n", n); ecx_close(&ctx); return 1; }

    ecx_configdc(&ctx);
    osal_usleep(500000);
    for (int s = 1; s <= n; s++) ctx.slavelist[s].PO2SOconfig = a6_setup;
    uint8_t io_map[4096] = {0};
    ecx_config_map_group(&ctx, io_map, 0);
    ec_groupt *grp = ctx.grouplist;
    for (int m = 0; m < n; m++)
    {
        rx[m] = (A6_RxPDO *)(grp->outputs + m * sizeof(A6_RxPDO));
        tx[m] = (A6_TxPDO *)(grp->inputs  + m * sizeof(A6_TxPDO));
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
    printf("SAFE_OP reached\n");

    for (int m = 0; m < n; m++) { rx[m]->control_word = 0x0000; rx[m]->target_position = tx[m]->position_actual; }
    for (int k = 0; k < 50; k++) { exchange(); osal_usleep(1000); }

    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);
    printf("OPERATIONAL reached\n");
    exchange();

    int     enabled[MAX_MOTORS] = {0};
    int32_t start_pos[MAX_MOTORS] = {0};
    int64   toff = 0;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    next.tv_nsec = ((next.tv_nsec / 1000000) + 1) * 1000000;

    /* enable barrier (all drives hold; non-pair drives just hold position) */
    int all_enabled = 0, watchdog = 0;
    while (running && !all_enabled && watchdog < 5000)
    {
        next.tv_nsec += CYCLE_NS + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        if (wkc > 0) ec_sync(ctx.DCtime, CYCLE_NS, &toff);

        all_enabled = 1;
        for (int m = 0; m < n; m++)
        {
            if (drive_ready(m, &enabled[m], &start_pos[m]))
            {
                rx[m]->target_position = start_pos[m];
                rx[m]->control_word = 0x000F;
            }
            if (!enabled[m]) all_enabled = 0;
        }
        ecx_send_processdata(&ctx);
        watchdog++;
    }
    if (!all_enabled) { printf("enable timeout\n"); disable_all(n); ecx_close(&ctx); return 1; }

    /* pull-to-torque */
    int pull_m = pull - 1;
    long steps = 0;
    int done = 0, hit = 0;
    double vel = 0.0;   /* wind-in velocity [counts/s], accel-limited like the bridge pre-tension */
    double dt  = (double)CYCLE_NS / 1e9;   /* 0.004 s */
    printf("pulling slave %d (windin_dir=%d) until |torque|>=%d ...\n", pull, windin_dir, torque);
    while (running && !done && steps < max_steps)
    {
        next.tv_nsec += CYCLE_NS + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        if (wkc > 0) ec_sync(ctx.DCtime, CYCLE_NS, &toff);

        for (int m = 0; m < n; m++)
        {
            if (!drive_ready(m, &enabled[m], &start_pos[m])) continue;
            if (m == pull_m)
            {
                /* Ramp the wind-in VELOCITY up to speed/dt, bounded by MAX_ACCEL.
                 * Stepping the target directly bounces the drive on the slack
                 * cable; the transient torque trips the threshold before the
                 * cable is actually taut (same fix as the bridge pre-tension). */
                double wind_vel = windin_dir * ((double)speed / dt);
                double amax = MAX_ACCEL * dt;
                double dv = wind_vel - vel;
                if (dv >  amax) dv =  amax;
                if (dv < -amax) dv = -amax;
                vel += dv;
                rx[m]->target_position += (int32_t)llround(vel * dt);
            }
            else
                rx[m]->target_position = tx[m]->position_actual; /* hold */
            rx[m]->control_word = 0x000F;
        }
        ecx_send_processdata(&ctx);

        if (abs(tx[pull_m]->torque_actual) >= torque) hit = 1;
        if (hit) { done = 1; }   /* stop the instant the threshold is crossed */
        steps++;
    }

    /* stop + settle: hold all at actual for a few cycles */
    for (int m = 0; m < n; m++) { rx[m]->target_position = tx[m]->position_actual; rx[m]->control_word = 0x000F; }
    for (int k = 0; k < 50; k++) { exchange(); osal_usleep(1000); }

    int32_t rawA = tx[slaveA - 1]->position_actual;
    int32_t rawB = tx[slaveB - 1]->position_actual;
    int16_t torA = tx[slaveA - 1]->torque_actual;
    int16_t torB = tx[slaveB - 1]->torque_actual;

    if (!hit)
    {
        printf("TIMEOUT: torque %d not reached after %ld steps (pull torque=%d)\n",
               torque, steps, tx[pull_m]->torque_actual);
        printf("RESULT %d %d %d %d %d %d\n", slaveA, (int)rawA, slaveB, (int)rawB, (int)torA, (int)torB);
        disable_all(n);
        shutdown();
        return 1;
    }

    printf("RESULT %d %d %d %d %d %d\n", slaveA, (int)rawA, slaveB, (int)rawB, (int)torA, (int)torB);

    /* HOLD: keep the drives enabled and holding the taut position, so the cable
     * stays taut for inspection, until Ctrl+C releases and exits. */
    printf("taut — holding position. Press Ctrl+C to release and exit.\n");
    while (running)
    {
        next.tv_nsec += CYCLE_NS + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        if (wkc > 0) ec_sync(ctx.DCtime, CYCLE_NS, &toff);

        for (int m = 0; m < n; m++)
        {
            if (!drive_ready(m, &enabled[m], &start_pos[m])) continue;
            rx[m]->control_word = 0x000F;   /* keep enabled; target holds at the taut position */
        }
        ecx_send_processdata(&ctx);
    }

    disable_all(n);
    shutdown();
    return 0;
}
