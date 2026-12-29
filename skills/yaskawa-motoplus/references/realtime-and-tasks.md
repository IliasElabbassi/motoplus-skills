# Real-time model, tasks and priorities

## Contents
- Runtime model and limits
- Priorities and slots
- Which APIs each priority may call
- Synchronising to the clocks
- Measuring the interpolation cycle
- Task hand-off patterns
- Timing with the OS tick (`mpGetRtc`, `mpTaskDelay`)

## Runtime model and limits

- At power-up the controller loads the `.out` from its internal storage and calls `mpUsrRoot`. Load status shows up in the
  system variable **`$B051`** (0 = loaded OK).
- The Programmer's manuals list these limits (HW1484526 §1.3 / §2.7 for YRC1000micro):

| Resource | Limit |
|---|---|
| Applications started | 1 in the manuals (some firmware can run more, and a vendor module such as a vision interface can be a second app: **check on the target**) |
| App size (code + static data) | 2 MB |
| Stack per task | fixed, about 40 KB (pass `MP_STACK_SIZE`; the SDK 2.0 header defines it as 0 = "optimum chosen automatically") |
| Sockets open at once | 20 |
| Dynamic memory | `malloc` is not supported; use static storage |

- `mpUsrRoot` runs at high priority. Do the setup, create the tasks, call `mpExitUsrRoot;`. If you do real work there,
  the pendant stops responding.

## Priorities and slots

| Constant | Value | Slots | Typical use | Budget per wake-up |
|---|---|---|---|---|
| `MP_PRI_IO_CLK_TAKE` | 0 | 1 | I/O-scan-synchronous logic | microseconds |
| `MP_PRI_IP_CLK_TAKE` | 1 | 1 | **Motion corrector** (one per controller) | microseconds (the manual warns that ≥10 µs can affect the system) |
| `MP_PRI_TIME_CRITICAL` | 2 | 1 | short urgent work | < ~1 ms |
| `MP_PRI_TIME_NORMAL` | 3 | 3 | supervisors, sockets, variable access, math | time-shared |

**The slots are per controller, not per app.** If another MotoPlus app (for example a camera vendor's interface module) already
holds the TIME_CRITICAL or IP_CLK slot, your `mpCreateTask` returns −1. Defensive defaults:
- Don't use TIME_CRITICAL unless you really need it. A SKILLSND receiver works fine at NORMAL.
- Check every `mpCreateTask` return value and raise a user alarm on failure.
- Write a "heartbeat" telemetry value (e.g. a D var) so you can tell from the pendant that the app is running.

**Two apps do coexist in practice.** On a YRC1000micro, a vision vendor's interface module and a tracking app ran side
by side (both listed under `{MotoPlus APL.} → {FILE LIST}`, `$B051 = 0`), although the manuals say one application. What
broke was the shared slot: the vendor module held TIME_CRITICAL, so the second app's SKILLSND receiver, created at that
priority, silently did not exist. A second app should budget for **IP_CLK 1 + NORMAL 2** and nothing else. Yaskawa's
statement that app and task limits can be raised by parameter was not backed by a parameter number: test on the target
early (load both, check `$B051`, check that every task started).

**Starving the system:** if any high-priority task doesn't yield for a long time (≈3 s), the controller raises **alarm 4479**
(MotoPlus MM task watchdog), turns servo power off and sets system output `#50901`. Shorter overruns make the pendant sluggish.

## Which APIs each priority may call

(The Programmer's manual has a section on API restrictions per priority. This is a summary, so check it for your firmware.)

- **I/O-clock task:** `mpReadIO` / `mpWriteIO`, simple variable get/put, `mpMsgQSend`, `mpSemGive`, `mpTaskDelay`,
  `mpClkAnnounce`, the stopwatch, `mpUsrWdogStart` / `mpUsrWdogClear`, the servo velocity/torque feedback and limit APIs.
- **Interpolation-clock task:** everything above **plus** the motion-correction APIs: `mpExRcsIncrementMove`,
  `mpMeiPutCorrPath`, `mpMeiIncrementMove`, `mpMeiPutSpdOverride`, `mpMeiGet*`.
- **NORMAL only:** sockets, kinematics and frame math (`mpConv*`, `mp*Frame`), `mpGetCartPos(Ex)`, `mpGetUserVars` /
  `mpPutUserVars` (which can block for several ms), anything that takes a semaphore internally: `mpSetServoPower`, `mpHold`,
  `mpResetAlarm`, `mpCancelError`, `mpStartJob`, `mpSetCurJob`, `mpMOVL` / `mpMOVJ` / `mpIMOV` / `mpPulseMOV*`, `mpUsrWdogCreate` / `Delete`, file APIs, `printf`.

The rule that is safest in practice: **the cycle task touches only volatile globals and the one motion API.** Do the variable
and I/O reads in a NORMAL task even when the cycle task is allowed to make them. This keeps the cycle task's run time flat.

## Synchronising to the clocks

```c
void CorrectorTask(void)                 /* created at MP_PRI_IP_CLK_TAKE */
{
    FOREVER {
        if (mpClkAnnounce(MP_INTERPOLATION_CLK) == ERROR) {
            mpTaskSuspend(0);            /* not in an IP-clock slot      */
        }
        /* read the snapshot, step, emit, clear the watchdog */
    }
}
```
`MP_IO_CLK` works the same way for an I/O-clock task. `FOREVER` is defined in the headers as `for (;;)`.

## Measuring the interpolation cycle

`mpClkGetPeriod()` exists in some Real headers, but at least one YRC1000micro firmware did **not** export it (the app failed to load).
A method that works on every controller:

1. The corrector increments `volatile unsigned long g_cycleCount` once per wake-up.
2. At startup a NORMAL task reads the count, sleeps about 1 s with `mpTaskDelay(ticks)`, then reads it again.
3. `cycle_us = elapsed_ms * 1000 / cycles`, snapped to the nearest standard value (1, 2, 4, 8 or 16 ms) when it is within ±20 %.
4. Publish it (e.g. to a D var). Convert every per-cycle setting (speed limits, accelerations, predicted travel)
   with it. If you assume 4 ms on a 2 ms controller, the robot runs **twice as fast** as intended.

The template `mpMain.c` implements this.

## Task hand-off patterns

| Data | Pattern |
|---|---|
| A single word (flag, target per axis) | `volatile` global, one writer and one reader. A 32-bit aligned store is atomic |
| A multi-word snapshot read by the cycle task | Double buffer: `g_buf[2]` + `volatile int g_idx`. The writer fills `g_buf[1-g_idx]`, then flips `g_idx`. The reader copies `g_buf[g_idx]` |
| Config shared by NORMAL tasks | Binary semaphore used as a mutex: `mpSemBCreate(SEM_Q_FIFO, SEM_FULL)`, `mpSemTake(sem, WAIT_FOREVER)` / `mpSemGive` |
| Events from NORMAL to NORMAL | `mpMsgQCreate` / `mpMsgQSend` / `mpMsgQReceive` |
| Slow request from a fast task | The fast task sets a request flag and the NORMAL task does the work (e.g. a parameter reload) |
| "Reset your state" from NORMAL to the cycle task | A `volatile` request code the cycle task consumes and clears. Publish the new snapshot **first**, then set the request, so the cycle task never resets against old data |
| A limit detected in the cycle task | The cycle task only sets flags (`g_envHit`, `g_stop`); the NORMAL task raises the alarm |

Never let the cycle task wait on anything. If the data isn't ready, use the last good value or ramp down.

## Timing with the OS tick

- `mpGetRtc()` returns the OS tick period in ms: **`float` on YRC1000/YRC1000micro, `int` on DX200**. Write
  `double tickMs = (double)mpGetRtc();` and it compiles everywhere.
- `mpTaskDelay(ticks)` sleeps in ticks: `mpTaskDelay((int)(ms / tickMs))`, and use at least 1.
- For a monotonic ms clock inside the app, the cycle task can advance its own counter by `cycle_us` each cycle (subtract with
  unsigned arithmetic so the comparisons survive the wrap).
