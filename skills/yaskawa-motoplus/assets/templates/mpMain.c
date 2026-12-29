#define _CRT_SECURE_NO_WARNINGS   /* must stay first: MSVC Sim build (strncpy) */
/******************************************************************************
 * mpMain.c  -  MotoPlus application skeleton (bounded real-time correction)
 *
 * What it does (replace the INPUT part with your own data source):
 *   A JOB sets a target offset in D variables and starts the app. Every
 *   interpolation cycle the app moves the robot toward that offset with
 *   mpExRcsIncrementMove, bounded by gain / max speed / max acceleration /
 *   dead-zone, and stops with a ramp on command, fault or watchdog.
 *
 * Tasks
 *   SupervisorTask   MP_PRI_TIME_NORMAL   watchdog, cycle measurement,
 *                                         parameters, start/stop, input,
 *                                         faults, telemetry
 *   SkillTask        MP_PRI_TIME_NORMAL   optional SKILLSND receiver
 *                                         ("APP_ON" / "APP_OFF")
 *   CorrectorTask    MP_PRI_IP_CLK_TAKE   per cycle: clear watchdog, step,
 *                                         emit. No I/O, no variables, no
 *                                         strings, no semaphores, no float.
 *
 * Interface (D variables, base APP_D_BASE = 1)   0 = documented default
 *   D001 CMD        start/stop when CMD_SRC = 0 (JOB writes 1 / 0). Edge
 *                   triggered: a 1 left over from before power-up is ignored
 *   D002 CMD_SRC    0 = D001 (default), 1 = SKILLSND        [read at boot]
 *   D003 GAIN       percent, default 100
 *   D004 MAX_SPEED  linear speed limit [mm/s], default 10
 *   D005 MAX_ACC    step change per cycle [um/cycle], default 1
 *   D006 DEADZONE   [um], default 0
 *   D007 ENVELOPE   max |offset| [um], default 50000 (50 mm) -> fault
 *   D008 AXIS_MASK  bit0..5 = X..Rz, default 0x07 (X, Y, Z)
 *   D009 MAX_ROT    angular speed limit [deg/s], default 5
 *   D010..D015      target offset X, Y, Z [um], Rx, Ry, Rz [0.0001 deg]
 * Telemetry (D050..)
 *   D050 heartbeat  D051 state (0 idle, 1 running, 2 fault)  D052 fault
 *   D053 cycle [us] D054 cycles counted in 1 s  D055..D060 applied X..Rz
 *   D061 SKILLSND receive: 0 OK, <0 refused by the controller, 1 listening
 *        (nothing received yet), 99 not listening (CMD_SRC was 0 at boot)
 *   D062 SKILLSND commands received since power-up
 *   D063 build number (APP_BUILD): which .out is on the controller
 * Alarm: APP_ALARM (8000) with sub-code = fault number (see AppFault).
 *
 * JOB (increment move needs a running WAIT):
 *   SET D010 20000 / SET D001 1 / WAIT IN#(1)=ON T=10.00 / SET D001 0
 * SKILLSND needs the robot assigned to the MotoPlus sensor API by controller
 * parameters (alarm 4475 otherwise): see references/inform-jobs.md.
 *
 * C89 for the controller's GCC 4.3: declarations at block top, no //.
 *****************************************************************************/
#include "motoPlus.h"
#include "mp_control.h"

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */
#define APP_NAME        "MyMotoPlusApp"
#define APP_VERSION     "1.00"
#define APP_BUILD       100L        /* telemetry: bump at every Real build   */
#define APP_D_BASE      1           /* first parameter D variable            */
#define APP_T_BASE      50          /* first telemetry D variable            */
#define APP_ALARM       8000        /* user alarm code (8000..8999)          */
#define APP_CTRL_GRP    0x01        /* R1                                    */
#define APP_SL_ID       MP_SL_ID1   /* SKILLSND channel                      */
#define APP_NAXES       6
#define APP_POLL_MS     10          /* supervisor period                     */
#define APP_TELEM_MS    50
#define APP_WDOG_MS     200
#define APP_DEFAULT_CYCLE_US 4000L  /* until measured                        */
#define APP_REJECT_KEEP_US 100000UL /* keep the speed over a refusal this
                                       short (gap between two WAITs)         */
#define APP_TELEM_BATCH 12          /* variables per mpPutVarData call       */

/* Set to 1 to use path correction (JOB runs MOVL after SKILLSND) instead of
 * the increment move (JOB waits on WAIT).                                    */
#define APP_USE_CORRPATH 0

enum { P_CMD = 0, P_CMD_SRC, P_GAIN, P_MAX_SPEED, P_MAX_ACC, P_DEADZONE,
       P_ENVELOPE, P_AXIS_MASK, P_MAX_ROT, P_TARGET, P_COUNT = P_TARGET + 6 };

enum { T_HEARTBEAT = 0, T_STATE, T_FAULT, T_CYCLE_US, T_CYCLE_CNT,
       T_APPLIED, T_SKL_RC = T_APPLIED + 6, T_SKL_CNT, T_BUILD, T_COUNT };

typedef enum {
    FAULT_NONE     = 0,
    FAULT_TASK     = 1,     /* a task could not be created (slot taken)      */
    FAULT_WDOG     = 2,     /* corrector stopped clearing the watchdog       */
    FAULT_ENVELOPE = 3,     /* requested offset outside the envelope         */
    FAULT_SKILL_RX = 4      /* SKILLSND channel not available to this app    */
} AppFault;

/* Snapshot read by the corrector every cycle: double-buffered so it is never
 * read half-written.                                                         */
typedef struct {
    long target[APP_NAXES];
    long gain;
    long maxStep;           /* um / cycle                                     */
    long maxStepRot;        /* 0.0001 deg / cycle                             */
    long maxAcc;
    long deadzone;
    long axisMask;
} AppHot;

/* ------------------------------------------------------------------------- */
/* Shared state (single writer per variable)                                 */
/* ------------------------------------------------------------------------- */
static AppHot          g_hot[2];
static volatile int    g_hotIdx    = 0;
static volatile int    g_running   = 0;    /* written by supervisor/skill    */
static volatile int    g_stop      = 0;    /* fault/watchdog -> ramp down    */
static volatile int    g_resetAcc  = 0;    /* start of a session             */
static volatile int    g_fault     = FAULT_NONE;
static volatile long   g_applied[APP_NAXES];
static volatile unsigned long g_cycleCount = 0;
static volatile int    g_wdReady   = 0;
static volatile int    g_skillOn   = -1;   /* -1 none, 0 off, 1 on request   */
static volatile long   g_cmdSrc    = 0;
static volatile long   g_sklRc     = 99;   /* see T_SKL_RC in the header     */
static volatile long   g_sklCnt    = 0;
static MP_WDG_HANDLE   g_wd;
static volatile long   g_cycleUs   = APP_DEFAULT_CYCLE_US;
static long            g_cyclesPerSec = 0;

int nTaskSup, nTaskSkill, nTaskCorr;

void SupervisorTask(void);
void SkillTask(void);
void CorrectorTask(void);
void onWdogExpire(MP_WDG_HANDLE h);
static void raiseFault(int fault, char *text);
static long readD(int index);
static void writeTelemetry(int state, long heartbeat);
static void publishHot(const AppHot *h);
static long msToTicks(double tickMs, long ms);

/* ========================================================================= */
/* Entry point: create tasks, check them, exit quickly                       */
/* ========================================================================= */
void mpUsrRoot(int arg1, int arg2, int arg3, int arg4, int arg5,
               int arg6, int arg7, int arg8, int arg9, int arg10)
{
    memset(g_hot, 0x00, sizeof(g_hot));

    nTaskSup   = mpCreateTask(MP_PRI_TIME_NORMAL, MP_STACK_SIZE,
                    (FUNCPTR)SupervisorTask,
                    arg1, arg2, arg3, arg4, arg5, arg6, arg7, arg8, arg9, arg10);
    nTaskSkill = mpCreateTask(MP_PRI_TIME_NORMAL, MP_STACK_SIZE,
                    (FUNCPTR)SkillTask,
                    arg1, arg2, arg3, arg4, arg5, arg6, arg7, arg8, arg9, arg10);
    nTaskCorr  = mpCreateTask(MP_PRI_IP_CLK_TAKE, MP_STACK_SIZE,
                    (FUNCPTR)CorrectorTask,
                    arg1, arg2, arg3, arg4, arg5, arg6, arg7, arg8, arg9, arg10);

    /* Priority slots are shared by every MotoPlus app on the controller:
     * make a missing task visible instead of failing silently.            */
    if (nTaskSup < 0 || nTaskSkill < 0 || nTaskCorr < 0) {
        g_fault = FAULT_TASK;
        mpSetAlarm(APP_ALARM, "APP: TASK NOT CREATED", FAULT_TASK);
    }

#if !defined(_MOTOPLUS_APP_SIMULATE) && !defined(DX100) && !defined(FS100)
    {
        MP_APPINFO_SEND_DATA sData;
        MP_STD_RSP_DATA      rData;
        memset(&sData, 0x00, sizeof(sData));
        memset(&rData, 0x00, sizeof(rData));
        strncpy(sData.AppName, APP_NAME,    MP_MAX_APP_NAME);
        strncpy(sData.Version, APP_VERSION, MP_MAX_APP_VERSION);
        strncpy(sData.Comment, "MotoPlus skeleton", MP_MAX_APP_COMMENT);
        mpApplicationInfoNotify(&sData, &rData);
    }
#endif

    mpExitUsrRoot;          /* high priority: never do real work here       */
}

/* ========================================================================= */
/* Supervisor (NORMAL): everything slow lives here                           */
/* ========================================================================= */
void SupervisorTask(void)
{
    double tickMs;
    long   pollTicks, heartbeat = 0, sinceTelem = 0;
    long   p[P_COUNT];
    long   envelope;
    int    prevCmd = 0, cmd, ax, i, state;
    AppHot h;

    /* Watchdog: create/start here (not allowed in cycle tasks).           */
    g_wd = mpUsrWdogCreate(APP_WDOG_MS, (MP_USR_WDG_ROUTINE)onWdogExpire);
    if (g_wd >= 0) {
        mpUsrWdogStart(g_wd);
        g_wdReady = 1;
    }

    /* mpGetRtc(): tick period in ms, float on YRC1000(micro), int on DX200 */
    tickMs = (double)mpGetRtc();
    if (tickMs <= 0.0) {
        tickMs = 1.0;
    }
    pollTicks = msToTicks(tickMs, APP_POLL_MS);

    /* Measure the interpolation cycle: count corrector wake-ups over ~1 s.
     * Do not assume 4 ms (2 ms controllers exist) and do not rely on
     * mpClkGetPeriod (not exported by every firmware).                    */
    {
        static const long std[5] = { 1000L, 2000L, 4000L, 8000L, 16000L };
        unsigned long c0, c1;
        long ticks = msToTicks(tickMs, 1000), us, k;

        c0 = g_cycleCount;
        mpTaskDelay((int)ticks);
        c1 = g_cycleCount;
        g_cyclesPerSec = (long)(c1 - c0);
        if (c1 > c0) {
            us = (long)((double)ticks * tickMs * 1000.0 / (double)(c1 - c0) + 0.5);
            for (k = 0; k < 5; k++) {           /* snap within +/- 20 %     */
                if (us * 10 >= std[k] * 8 && us * 10 <= std[k] * 12) {
                    us = std[k];
                    break;
                }
            }
            g_cycleUs = us;
        }
    }

    g_cmdSrc = readD(APP_D_BASE + P_CMD_SRC);   /* read at boot only        */

    /* The start command is an edge. Take the value found at boot as the
     * baseline, so a 1 left over from before the power cycle starts nothing
     * until the JOB writes 0 and then 1 again.                             */
    if (g_cmdSrc != 1) {
        prevCmd = (readD(APP_D_BASE + P_CMD) != 0);
    }

    FOREVER {
        mpTaskDelay((int)pollTicks);
        heartbeat++;

        /* ---- start / stop ------------------------------------------------ */
        if (g_cmdSrc == 1) {
            cmd = (g_skillOn == 1) ? 1 : (g_skillOn == 0 ? 0 : prevCmd);
        } else {
            cmd = (readD(APP_D_BASE + P_CMD) != 0);
        }

        if (cmd && !prevCmd) {                  /* rising edge: new session */
            g_fault    = FAULT_NONE;
            g_stop     = 0;
            g_resetAcc = 1;
        }

        /* ---- parameters + input (re-read every poll so a JOB can move
         *      the target while running; replace with your data source) --- */
        for (i = 0; i < P_COUNT; i++) {
            p[i] = readD(APP_D_BASE + i);
        }
        memset(&h, 0x00, sizeof(h));
        h.gain       = (p[P_GAIN]      > 0) ? p[P_GAIN]      : 100;
        h.maxStep    = mpcPerCycle(((p[P_MAX_SPEED] > 0) ? p[P_MAX_SPEED] : 10) * 1000L,
                                   g_cycleUs);
        h.maxStepRot = mpcPerCycle(((p[P_MAX_ROT]   > 0) ? p[P_MAX_ROT]   : 5) * 10000L,
                                   g_cycleUs);
        h.maxAcc     = (p[P_MAX_ACC]   > 0) ? p[P_MAX_ACC]   : 1;
        h.deadzone   = (p[P_DEADZONE]  > 0) ? p[P_DEADZONE]  : 0;
        h.axisMask   = (p[P_AXIS_MASK] > 0) ? p[P_AXIS_MASK] : 0x07;
        envelope     = (p[P_ENVELOPE]  > 0) ? p[P_ENVELOPE]  : 50000L;

        for (ax = 0; ax < APP_NAXES; ax++) {
            h.target[ax] = (h.axisMask & (1 << ax)) ? p[P_TARGET + ax] : 0;
            if (ax < 3 && cmd &&
                (h.target[ax] > envelope || h.target[ax] < -envelope)) {
                raiseFault(FAULT_ENVELOPE, "APP: ENVELOPE");
            }
        }
        publishHot(&h);

        g_running = cmd;
        prevCmd   = cmd;

        /* ---- telemetry --------------------------------------------------- */
        sinceTelem += APP_POLL_MS;
        if (sinceTelem >= APP_TELEM_MS) {
            sinceTelem = 0;
            state = (g_fault != FAULT_NONE) ? 2 : (g_running ? 1 : 0);
            writeTelemetry(state, heartbeat);
        }
    }
}

/* ========================================================================= */
/* SKILLSND receiver (NORMAL). Idle unless CMD_SRC = 1, because receiving on */
/* a channel another app owns only produces errors.                          */
/* ========================================================================= */
void SkillTask(void)
{
    SYS2MP_SENS_MSG msg;
    int rc, reported = 0;

    memset(&msg, 0x00, sizeof(msg));
    mpTaskDelay(100);                   /* let the supervisor read CMD_SRC  */
    if (g_cmdSrc != 1) {
        FOREVER {
            mpTaskDelay(1000);
        }
    }

    FOREVER {
        if (g_sklRc == 99) {
            g_sklRc = 1;                /* listening, nothing received yet  */
        }
        rc = mpReceiveSkillCommand(APP_SL_ID, &msg);   /* blocks           */
        g_sklRc = rc;
        if (rc != OK) {
            /* Refused at once (typically -1 right at start-up): the
             * controller has not assigned this robot to the MotoPlus sensor
             * API, and SKILLSND raises alarm 4475. That is a controller
             * parameter, not a code problem. Report once, retry slowly.   */
            if (!reported) {
                reported = 1;
                raiseFault(FAULT_SKILL_RX, "APP: SKILL RECEIVE ERROR");
            }
            mpTaskDelay(10);
            continue;
        }
        if (reported) {                 /* the refusal was temporary        */
            reported = 0;
            if (g_fault == FAULT_SKILL_RX) {
                g_fault = FAULT_NONE;
            }
        }
        g_sklCnt++;
        if (msg.main_comm == MP_SKILL_COMM) {
            if (msg.sub_comm == MP_SKILL_SEND) {
                if (strncmp(msg.cmd, "APP_ON", 6) == 0) {
                    g_skillOn = 1;
                } else if (strncmp(msg.cmd, "APP_OFF", 7) == 0) {
                    g_skillOn = 0;
                }
            } else if (msg.sub_comm == MP_SKILL_END) {
                g_skillOn = 0;          /* JOB stopped / forced end         */
            }
        }
        mpEndSkillCommandProcess(APP_SL_ID, &msg);     /* release the JOB  */
    }
}

/* ========================================================================= */
/* Corrector (IP clock): tiny, deterministic, never blocks                   */
/* ========================================================================= */
void CorrectorTask(void)
{
#if APP_USE_CORRPATH
    static MP_POS_DATA   out;
#else
    static MP_EXPOS_DATA out;
#endif
    static long acc[APP_NAXES], last[APP_NAXES];
    static unsigned long rejUs = 0;     /* time steps have been refused     */
    long step[APP_NAXES];
    AppHot h;
    int ax, rc, active;

    memset(&out, 0x00, sizeof(out));
    out.ctrl_grp                        = APP_CTRL_GRP;
    out.grp_pos_info[0].pos_tag.data[0] = 0x3F;            /* X..Rz         */
#if APP_USE_CORRPATH
    out.grp_pos_info[0].pos_tag.data[3] = MP_CORR_BF_DTYPE;
#else
    out.grp_pos_info[0].pos_tag.data[3] = MP_INC_BF_DTYPE; /* base frame    */
#endif

    FOREVER {
        if (mpClkAnnounce(MP_INTERPOLATION_CLK) == ERROR) {
            mpTaskSuspend(0);           /* not in an IP-clock slot          */
        }
        g_cycleCount++;
        if (g_wdReady) {
            mpUsrWdogClear(g_wd);
        }

        if (g_resetAcc) {
            for (ax = 0; ax < APP_NAXES; ax++) {
                acc[ax] = last[ax] = 0;
            }
            g_resetAcc = 0;
        }

        memcpy(&h, &g_hot[g_hotIdx], sizeof(h));
        active = 0;

        for (ax = 0; ax < APP_NAXES; ax++) {
            if (g_running && !g_stop) {
                step[ax] = mpcStep(h.target[ax], &acc[ax], last[ax], h.gain,
                                   (ax < 3) ? h.maxStep : h.maxStepRot,
                                   h.deadzone, h.maxAcc);
            } else {
                step[ax] = mpcRampDown(last[ax]);   /* stop smoothly         */
                acc[ax] += step[ax];
            }
            if (step[ax] != 0) {
                active = 1;
            }
        }

        if (!active) {
            for (ax = 0; ax < APP_NAXES; ax++) {
                last[ax] = 0;
            }
            rejUs = 0;
            continue;                   /* emit nothing when idle           */
        }

        for (ax = 0; ax < APP_NAXES; ax++) {
            out.grp_pos_info[0].pos[ax] = step[ax];
        }
#if APP_USE_CORRPATH
        rc = mpMeiPutCorrPath(APP_SL_ID, &out);
#else
        rc = mpExRcsIncrementMove(&out);
#endif
        /* A refused step (e.g. the JOB is between two WAITs) did not move
         * the robot: undo it, so the accumulator equals what the robot did.
         * But keep the speed over a short refusal: the JOB passes a few
         * SET / CALL / JUMP lines in some ms, and restarting from zero through
         * the acceleration limit each time shows as stop-and-go motion. The
         * missed distance is caught up within the speed limit. A longer
         * refusal means the robot really stands: restart from zero.        */
        if (rc != 0) {
            if (rejUs <= APP_REJECT_KEEP_US) {
                rejUs += (unsigned long)g_cycleUs;
            }
        } else {
            rejUs = 0;
        }
        for (ax = 0; ax < APP_NAXES; ax++) {
            if (rc != 0) {
                acc[ax] -= step[ax];
                if (rejUs > APP_REJECT_KEEP_US) {
                    step[ax] = 0;
                }
            }
            last[ax]       = step[ax];
            g_applied[ax]  = acc[ax];
        }
    }
}

/* ========================================================================= */
/* Helpers                                                                   */
/* ========================================================================= */
void onWdogExpire(MP_WDG_HANDLE h)
{
    (void)h;                /* the controller turns servo power off         */
    g_stop  = 1;
    g_fault = FAULT_WDOG;
    mpSetAlarm(APP_ALARM, "APP: WATCHDOG", FAULT_WDOG);
}

/* Only the first fault of a session raises an alarm (no alarm floods).     */
static void raiseFault(int fault, char *text)
{
    if (g_fault != FAULT_NONE) {
        return;
    }
    g_fault = fault;
    g_stop  = 1;
    mpSetAlarm(APP_ALARM, text, (UCHAR)fault);
}

static long readD(int index)
{
    MP_VAR_INFO vi;
    LONG        val = 0;

    vi.usType  = MP_RESTYPE_VAR_D;
    vi.usIndex = (USHORT)index;
    if (mpGetVarData(&vi, &val, 1) != OK) {
        return 0;
    }
    return (long)val;
}

static void writeTelemetry(int state, long heartbeat)
{
    MP_VAR_DATA tv[T_COUNT];
    int i, n;

    for (i = 0; i < T_COUNT; i++) {
        tv[i].usType  = MP_RESTYPE_VAR_D;
        tv[i].usIndex = (USHORT)(APP_T_BASE + i);
    }
    tv[T_HEARTBEAT].ulValue = heartbeat;
    tv[T_STATE].ulValue     = state;
    tv[T_FAULT].ulValue     = g_fault;
    tv[T_CYCLE_US].ulValue  = g_cycleUs;
    tv[T_CYCLE_CNT].ulValue = g_cyclesPerSec;
    for (i = 0; i < APP_NAXES; i++) {
        tv[T_APPLIED + i].ulValue = g_applied[i];
    }
    tv[T_SKL_RC].ulValue  = g_sklRc;
    tv[T_SKL_CNT].ulValue = g_sklCnt;
    tv[T_BUILD].ulValue   = APP_BUILD;
    for (i = 0; i < T_COUNT; i += APP_TELEM_BATCH) {    /* small batches    */
        n = T_COUNT - i;
        if (n > APP_TELEM_BATCH) {
            n = APP_TELEM_BATCH;
        }
        mpPutVarData(&tv[i], n);        /* failures are not fatal           */
    }
}

static void publishHot(const AppHot *h)
{
    int w = 1 - g_hotIdx;

    memcpy(&g_hot[w], h, sizeof(AppHot));
    g_hotIdx = w;                       /* single store: atomic flip        */
}

static long msToTicks(double tickMs, long ms)
{
    long t = (long)((double)ms / tickMs);

    return (t < 1) ? 1 : t;
}
