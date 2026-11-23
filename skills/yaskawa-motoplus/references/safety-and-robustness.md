# Safety and robustness

## Contents
- What the controller does for you (and what it doesn't)
- User watchdog
- Faults and alarms
- Required application safeguards
- Bring-up test plan

> Software limits **add to** the cell's safety-rated circuits (e-stop, fences, light curtains, functional
> safety unit) and never replace them. A risk assessment of the cell is still required.

## What the controller does for you (and what it doesn't)

It does:
- the man-machine task watchdog: a high-priority task hogging the CPU → **alarm 4479, servo off**;
- servo off if your user watchdog expires;
- its own speed, acceleration, reachability and collision alarms on whatever motion you command.

It doesn't:
- limit the size of your increments or corrections (a camera glitch becomes a violent move);
- protect memory: a stack overflow or bad pointer can hang the controller → servo off and shutdown;
- arbitrate between your variable and I/O writes and the pendant or JOBs.

## User watchdog

```c
/* NORMAL task, once */
g_wd = mpUsrWdogCreate(200, (MP_USR_WDG_ROUTINE)onWdog);   /* ms */
if (g_wd >= 0) { mpUsrWdogStart(g_wd); g_wdReady = 1; }

/* cycle task, every cycle */
if (g_wdReady) mpUsrWdogClear(g_wd);

void onWdog(MP_WDG_HANDLE h) { g_stop = 1; mpSetAlarm(8000, "APP WATCHDOG", 1); }
```
Pick a timeout well above any normal jitter (≥ 50 cycles) but short enough to stop a runaway. There are at most 2 user watchdogs.

## Faults and alarms

- One user alarm code per app (in 8000–8999), with the **subcode = your fault number**, and a table of fault numbers in the docs.
- Raise **only the first fault of a session**. After a stop, other limits trip one after another, and re-raising them floods the pendant.
- Expose the fault number in a telemetry D var as well, and clear it at the next start command.
- On a fault: set `g_stop`, the cycle task ramps the step to zero, then idles. Restarting needs an explicit new start command.

## Required application safeguards

Check each one in code review:

- [ ] **Per-cycle step clamp** on every axis (linear and angular separately).
- [ ] **Acceleration limit** (no jump from standstill to full speed).
- [ ] **Total-correction envelope** per axis → stop + alarm, never a silent clamp. Make it tighter on the collision-risk axes (often Z, Rx, Ry).
- [ ] **Freshness:** stop when no new data arrives within N expected periods, and when the data is older than a maximum prediction horizon.
- [ ] **Input validation:** range, frame/dtype/tool checks, all-zero rejection, jump/outlier gating, a sequence counter that only moves forward.
- [ ] **Ramp-down** on every stop path (fault, stop command, data lost, JOB left the window).
- [ ] **Task-creation checks** and an alarm if any task is missing.
- [ ] **Watchdog** created, started and cleared from the cycle task.
- [ ] **Defaults** for every parameter, and refuse values outside a sane range.
- [ ] No unbounded loops in high-priority tasks, and no blocking calls there.
- [ ] Integer overflow reviewed for `speed × time` and `gain × error` products.

## Bring-up test plan

1. Load with motion **disabled** (e.g. an axis mask of 0, or `MAX_STEP = 0`). Check `$B051`, the heartbeat and every task.
2. Check the input path: values, units, sign, frame against known poses (jog the robot to a measured point).
3. Check the cycle time (telemetry) and that the cycle task never misses (cycles counted per second).
4. First motion: one axis, a tiny step limit, the robot far from obstacles, low override, a hand on the e-stop.
5. Inject faults: unplug or stop the data source, send garbage and jumps, stop the JOB in the middle of the window, press HOLD, e-stop.
   Each one must ramp down and raise the documented alarm.
6. Raise the limits **one at a time** and log every value you tested.
7. Soak test (hours): no drift in the accumulators, no alarm floods, recovery after a power cycle.
