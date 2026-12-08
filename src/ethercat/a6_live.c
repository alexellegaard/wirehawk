/* a6_live.c — live keyboard jog of the four winches from the laptop over SSH.
 *
 * Holds the EtherCAT connection open and all four drives enabled, then reads
 * the keyboard in raw mode so you can drive the cable ends while standing at
 * the tie point:
 *
 *   hold 1 / 2 / 3 / 4   move that winch (hold = continuous, release = stop)
 *   +                    set direction to EXTEND; each further press speeds up
 *   -                    set direction to RETRACT; each further press speeds up
 *   x                    print the current raw encoder counts (0x6064) for all motors
 *   q  (or Ctrl+C)       quit
 *   0 or space           stop all motors
 *
 * You can hold several number keys at once; every held motor moves in the same
 * direction at the same speed.
 *
 * Direction convention (matches the bridge `direction: -1` = positive raw
 * counts = cable pays OUT):
 *   EXTEND  (pay out, rope end away from winch) = raw target increases
 *   RETRACT (wind in, rope end toward winch)    = raw target decreases
 *
 * Usage:
 *   sudo ./a6_live <ifname>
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
#include <termios.h>
#include <unistd.h>

#define CYCLE_NS      4000000L
#define RT_CPU        3
#define MAX_MOTORS    4

#define RELEASE_LONG_CYCLES   200   /* 800 ms: survive the terminal's initial auto-repeat delay */
#define RELEASE_SHORT_CYCLES   37   /* 148 ms: snappy release once a hold is confirmed */

static const int SPEED_STEPS[] = {100, 200, 400, 800, 1600, 3200};  /* counts/cycle */
#define MAX_SPEED_LEVEL ((int)(sizeof(SPEED_STEPS) / sizeof(SPEED_STEPS[0])))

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
static struct termios orig_tio;

static void sighandler(int sig) { (void)sig; running = 0; }

static void set_raw(void)
{
    tcgetattr(STDIN_FILENO, &orig_tio);
    struct termios t = orig_tio;
    t.c_lflag &= ~(ICANON | ECHO);   /* keep ISIG so Ctrl+C still raises SIGINT */
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &t);
}

static void restore(void)
{
    tcsetattr(STDIN_FILENO, TCSANOW, &orig_tio);
    printf("\n");
}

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
    if (argc < 2)
    {
        printf("Usage: sudo ./a6_live <ifname> [accel]\n");
        printf("  accel = velocity ramp [counts/cycle^2], default 150 (lower = smoother stop, more travel)\n");
        return 1;
    }
    const char *ifname = argv[1];
    int accel = (argc >= 3) ? atoi(argv[2]) : 150;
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

    set_raw();
    printf("Live jog ready.\n");
    printf("  hold 1/2/3/4 = move that winch    + = extend (speed up)   - = retract (speed up)\n");
    printf("  x = print raw encoder counts      0/space = stop all       q or Ctrl+C = quit\n");

    int      active[MAX_MOTORS] = {0};
    uint32_t seen[MAX_MOTORS] = {0};
    uint32_t last_seen[MAX_MOTORS] = {0};
    int      vel[MAX_MOTORS] = {0};   /* current velocity [counts/cycle], accel-limited */
    int      dir = 1;        /* +1 extend, -1 retract */
    int      speed_level = 1;
    uint32_t cycle = 0;

    while (running)
    {
        next.tv_nsec += CYCLE_NS + toff;
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        if (wkc > 0) ec_sync(ctx.DCtime, CYCLE_NS, &toff);

        /* keyboard (non-blocking; VMIN=0) */
        char buf[32];
        ssize_t nr = read(STDIN_FILENO, buf, sizeof(buf));
        for (ssize_t i = 0; i < nr; i++)
        {
            char c = buf[i];
            if (c >= '1' && c <= '4')
            {
                int m = c - '1';
                if (active[m]) seen[m]++;
                else { seen[m] = 1; printf("[motor %d ON] dir=%s speed=L%d\n", m + 1, dir > 0 ? "OUT" : "IN ", speed_level); }
                active[m] = 1;
                last_seen[m] = cycle;
            }
            else if (c == '+')
            {
                if (dir == 1) { if (speed_level < MAX_SPEED_LEVEL) speed_level++; }
                else { dir = 1; speed_level = 1; }
                printf("[dir=OUT speed=L%d]\n", speed_level);
            }
            else if (c == '-')
            {
                if (dir == -1) { if (speed_level < MAX_SPEED_LEVEL) speed_level++; }
                else { dir = -1; speed_level = 1; }
                printf("[dir=IN  speed=L%d]\n", speed_level);
            }
            else if (c == 'q' || c == 'Q')
            {
                running = 0;
            }
            else if (c == '0' || c == ' ')
            {
                for (int m = 0; m < n; m++) { if (active[m]) { active[m] = 0; seen[m] = 0; printf("[motor %d OFF]\n", m + 1); } }
            }
            else if (c == 'x' || c == 'X')
            {
                printf("[counts]");
                for (int m = 0; m < n; m++) printf(" %d", tx[m]->position_actual);
                printf("\n");
            }
        }

        /* release detection: held keys auto-repeat, so a long silence = released */
        for (int m = 0; m < n; m++)
        {
            if (!active[m]) continue;
            uint32_t limit = (seen[m] >= 2) ? RELEASE_SHORT_CYCLES : RELEASE_LONG_CYCLES;
            if (cycle - last_seen[m] > limit)
            {
                active[m] = 0;
                seen[m] = 0;
                printf("[motor %d OFF]\n", m + 1);
            }
        }

        int step = dir * SPEED_STEPS[speed_level - 1];
        for (int m = 0; m < n; m++)
        {
            if (!drive_ready(m, &enabled[m], &start_pos[m])) continue;
            /* velocity profile: ramp toward the target velocity (dir*speed while the
             * key is held, 0 once released) at a bounded acceleration, so start,
             * stop and direction change are smooth instead of a velocity step. */
            int target_vel = active[m] ? step : 0;
            int dv = target_vel - vel[m];
            if (dv > accel) dv = accel;
            if (dv < -accel) dv = -accel;
            vel[m] += dv;
            if (vel[m] != 0)
                rx[m]->target_position += vel[m];
            /* else: hold the target in place (don't re-pin to actual) so the drive
             * settles at the commanded point without a reverse kick */
            rx[m]->control_word = 0x000F;
        }
        ecx_send_processdata(&ctx);
        cycle++;
    }

    /* stop + settle */
    for (int m = 0; m < n; m++) { rx[m]->target_position = tx[m]->position_actual; rx[m]->control_word = 0x000F; }
    for (int k = 0; k < 50; k++) { exchange(); osal_usleep(1000); }

    restore();
    printf("quitting\n");
    disable_all(n);
    shutdown();
    return 0;
}
