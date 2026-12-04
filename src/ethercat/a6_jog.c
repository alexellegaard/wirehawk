/* a6_jog.c — jog ONE winch from the laptop: extend or retract its cable by a
 * fixed amount, or continuously until Ctrl+C.
 *
 * Enables all four drives (so the three you are NOT jogging stay actively held
 * and their mast-run cable can't unwind), then ramps the selected drive's
 * target at `speed` counts/cycle toward the goal.
 *
 * Direction convention (matches the bridge `direction: -1` = "positive raw
 * counts = cable pays OUT"):
 *   dir = -1  RETRACT (wind in, rope end moves toward the winch, raw decreases)
 *   dir = +1  EXTEND  (pay out, rope end moves away from the winch, raw increases)
 *
 * Usage:
 *   sudo ./a6_jog <ifname> <motor> <dir> <amount> [speed]
 *     motor  : 1-based slave index (slave = mast#).
 *     dir    : -1 retract, +1 extend.
 *     amount : counts to move (>0), or 0 = jog continuously until Ctrl+C.
 *     speed  : counts/cycle (default 500 ~ 0.06 m/s on the core layer).
 *
 * Prints one line at the end:  RESULT <motor> <start_raw> <end_raw>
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

#define CYCLE_NS      4000000L
#define ENCODER_RES   131072L
#define RT_CPU        3
#define MAX_MOTORS    4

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
    int8_t   mode = 8;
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

static int drive_ready(int m, int *enabled, int32_t *start_pos)
{
    uint16_t sw = tx[m]->status_word, state = sw & 0x006F;
    if (sw & 0x0008)
    {
        rx[m]->control_word = 0x0080;
        *enabled = 0;
        rx[m]->target_position = tx[m]->position_actual;
        return 0;
    }
    if (!*enabled)
    {
        rx[m]->target_position = tx[m]->position_actual;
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
    if (argc < 5)
    {
        printf("Usage: sudo ./a6_jog <ifname> <motor> <dir> <amount> [speed] [accel]\n");
        printf("  motor  1..4 (slave = mast#)   dir  -1=retract +1=extend\n");
        printf("  amount counts (>0), or 0 = continuous jog until Ctrl+C\n");
        printf("  accel  = velocity ramp [counts/cycle^2], default 150\n");
        return 1;
    }
    const char *ifname = argv[1];
    int motor  = atoi(argv[2]);
    int dir    = atoi(argv[3]);
    int amount = atoi(argv[4]);
    int speed  = (argc >= 6) ? atoi(argv[5]) : 500;
    int accel  = (argc >= 7) ? atoi(argv[6]) : 150;
    if (dir != 1 && dir != -1) { printf("dir must be +1 (extend) or -1 (retract)\n"); return 1; }
    if (motor < 1) { printf("motor is 1-based\n"); return 1; }
    if (amount < 0) { printf("amount must be >= 0\n"); return 1; }
    if (speed <= 0) speed = 500;
    if (accel <= 0) accel = 150;

    signal(SIGINT, sighandler);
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
    if (motor > n) { printf("motor out of range (1..%d)\n", n); ecx_close(&ctx); return 1; }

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

    int motor_m = motor - 1;
    int32_t start_raw = tx[motor_m]->position_actual;
    int32_t goal = start_raw + dir * amount;
    int continuous = (amount == 0);

    printf("%s motor %d by %d counts", (dir > 0) ? "extending" : "retracting", motor, amount);
    if (continuous) printf(" (continuous; Ctrl+C to stop)");
    printf(" ...\n");

    int vel = 0;          /* current velocity [counts/cycle], accel-limited */
    int stopping = 0;     /* 1 once a stop has been requested (Ctrl+C or goal reached) */
    int stopped = 0;      /* 1 once vel reached 0 after a stop request */

    while (!stopped)
    {
        next.tv_nsec += CYCLE_NS + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        if (wkc > 0) ec_sync(ctx.DCtime, CYCLE_NS, &toff);

        for (int m = 0; m < n; m++)
        {
            if (!drive_ready(m, &enabled[m], &start_pos[m])) continue;
            if (m == motor_m)
            {
                if (continuous)
                {
                    if (!running) stopping = 1;          /* Ctrl+C -> begin decel */
                    if (stopping)
                        vel = (vel > accel) ? vel - accel : 0;
                    else
                        vel = (vel + accel < speed) ? vel + accel : speed;  /* accel-limited ramp up */
                    rx[m]->target_position += dir * vel;
                    if (stopping && vel == 0) stopped = 1;
                }
                else
                {
                    /* trapezoidal: accel -> cruise -> decel, stop exactly at goal */
                    int rem = dir * (goal - rx[m]->target_position);
                    if (rem <= 0)
                    {
                        rx[m]->target_position = goal;
                        vel = 0;
                        stopped = 1;
                    }
                    else
                    {
                        int stop_d = (vel * vel) / (2 * accel);
                        if (rem <= stop_d)
                            vel = (vel > accel) ? vel - accel : 0;
                        else
                            vel = (vel + accel < speed) ? vel + accel : speed;
                        rx[m]->target_position += dir * vel;
                    }
                }
            }
            else
                rx[m]->target_position = tx[m]->position_actual;
            rx[m]->control_word = 0x000F;
        }
        ecx_send_processdata(&ctx);
    }

    /* hold + settle */
    for (int m = 0; m < n; m++) { rx[m]->target_position = tx[m]->position_actual; rx[m]->control_word = 0x000F; }
    for (int k = 0; k < 50; k++) { exchange(); osal_usleep(1000); }

    int32_t end_raw = tx[motor_m]->position_actual;
    printf("RESULT %d %d %d\n", motor, (int)start_raw, (int)end_raw);

    disable_all(n);
    shutdown();
    return 0;
}
