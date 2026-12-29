# Troubleshooting

## Contents
- Alarm and error codes
- The app doesn't load or start
- The robot doesn't move
- The robot moves wrong (speed, direction, offset)
- Build and link errors

## Alarm and error codes

| Code | Meaning | Usual cause → fix |
|---|---|---|
| **1020 [1]** | Application load error: more than one app | Another `.out` is loaded and the firmware allows only one → delete it, or confirm with Yaskawa that multiple apps are supported |
| **1020 [4]** | App too large | > 2 MB of code + static data → shrink the static buffers |
| **1020 [5]** (with 4207 / 1050 after it) | Unresolved symbol at load | The `.out` calls a function the controller doesn't export (64-bit division helpers, an API missing on this firmware) → `check_out_symbols.py`, remove it. The trio 1020 + 4207 + 1050 at power-up right after a new build means "your `.out` did not load": reload the last good one |
| **4479** | MotoPlus MM task watchdog | A high-priority task hogged the CPU → move the work to NORMAL, check for loops without `mpClkAnnounce` / `mpTaskDelay` |
| **4475** "CANNOT EXECUTE JOB (NO ROBOT)" at `SKILLSND` | The robot is not defined as using the MotoPlus sensor API, or the JOB has no robot | In this order: (1) controller parameters that assign the robot to the sensor API (one YRC1000micro: `S3D257 = 16`, `S3D346 = 16`; undocumented, confirm with Yaskawa); (2) an `SL5`/`SL6` tag in a robot JOB → remove the tag; (3) the JOB has no control group → run it as the robot's master JOB; (4) nobody listens: receive task not created (slot taken) → check `mpCreateTask`. Workaround meanwhile: D-var start/stop + increment move. See inform-jobs.md |
| **4524** "CANNOT EXECUTE INST (CONCUR JOB)" | `SKILLSND` executed in a concurrent JOB | Run it in the robot's master JOB |
| **4474** "wrong control group axis" at `CALL` / `JUMP` / `PSTART` | A JOB without a control group calls or starts a JOB that has one (e.g. a vendor JOB with `GROUP1 RB1`) | Do the robot work and those calls in the master JOB; keep sub tasks to variables and I/O (inform-jobs.md) |
| **3190 [4]** | Error in job data record (on JOB load) | The same `Cnnnnn` is used by two motion steps, NPOS doesn't match, or the header declares positions the JOB never uses (then reported at the `END` line) → `lint_jbi.py` |
| **8000–8999** | Your own user alarms | Look up the subcode in your fault table. The pendant's detail page can show "file not found (alarm8000.csv)": that appears to be only the missing help-text file, not a second fault |
| `$B051 ≠ 0` | App not loaded | See 1020 and the option setting `MotoPlus FUNC. = USED` |

When a controller alarm survives two code fixes, stop changing code and read the alarm's own text on the pendant: 4475's
detail page names both causes (control group, sensor-API assignment). Controller configuration is a legitimate suspect.

## The app doesn't load or start

1. Is `MotoPlus FUNC.` set to USED? Is the app listed under `{MotoPlus APL.} → {FILE LIST}`? Is autostart on?
2. Is `$B051` 0? Is there an alarm 1020 with a subcode?
3. **New build fails but the previous one loaded** → compare the unresolved symbols (`check_out_symbols.py new.out --baseline old.out`).
4. It loads but nothing happens → a task wasn't created because another app holds its priority slot. Check the `mpCreateTask` return values
   (alarm on < 0). Write a heartbeat D var from each task.
5. It crashes at startup → check for a large local array (stack overflow), an uninitialised pointer, or work done in `mpUsrRoot`.

## The robot doesn't move

| Symptom | Check |
|---|---|
| Increment move returns −1 | The robot's JOB isn't on a `WAIT` (it is already past it, the timeout expired, or the `WAIT` is in a group-less sub task) |
| Increment move returns −2 | The JOB isn't running (PLAY start) |
| Path correction has no effect | No move instruction is running, SKILLSND never reached the app (−14 = no session), wrong SL_ID, or the axis mask is 0 |
| Nothing at all | Is the app's "tracking on" flag set? Is the data fresh? Is the step clamped to 0? Is the fault flag set? Is the `WAIT`'s input already ON (the window closes at once)? Look at the telemetry |
| SKILLSND hangs the JOB | The receive task doesn't call `mpEndSkillCommandProcess`, or it is blocked |
| SKILLSND passes, the app never sees it | An `SL1` tag (not a MotoPlus area: no alarm, no delivery), or the app wasn't listening (command source read at boot: power-cycle after changing it) |
| Starts moving at power-up | A start flag left at 1 before the power cycle was taken as a rising edge → baseline the first read |

## The robot moves wrong (speed, direction, offset)

- **2× too fast or too slow:** the assumed cycle (4 ms) differs from the real one (often 2 ms). Measure it and scale the per-cycle limits.
- **Moves the wrong way:** a sign error in the frame or axis mapping, a conveyor direction parameter, or on DX200 the absolute-angle sign parameter (see porting.md).
- **Constant offset at every position:** the tool/TCP definition differs between the data and the robot (e.g. a pose stored with tool 0).
- **Offset that depends on position:** calibration error (hand-eye or user frame), not the app.
- **Offset that grows with target speed:** latency is not compensated → measure the delay from capture to data and predict ahead.
  Don't tune a latency parameter to hide a static offset: fix the static offset first.
- **Offset that grows with time at constant speed:** the speed value is wrong (measure the conveyor).
- **Jerky start or overshoot:** add an acceleration limit, a braking limit and feed-forward (see motion-control.md).
- **Stops and starts while following:** each short refusal between two `WAIT`s resets the speed to zero → keep the speed
  over refusals shorter than ~100 ms (motion-control.md, "Refused steps").
- **Jumps back at every new measurement:** the JOB makes an absolute move (`MOVL P…`) while the app still counts the
  correction applied before it → one approach move only, or re-anchor at each one (tracking.md).
- **Offset grows at every new measurement, with path correction:** the controller keeps the path shift into the next
  move and the app restarted from zero → carry the total path correction across targets.
- **The tool rotates for no reason:** rotations are corrected from noisy orientation data → mask them out.
- **Stops after a fixed time of following:** the total-correction envelope is reached (`envelope ÷ speed` seconds). That is
  the session limit working: end the session and return before it.
- **Alarms alternate after a stop:** two limits trip in turn (data too old, envelope) → raise only the first fault of a
  session, and size the envelope above `speed × horizon` so the meaningful one comes first.
- **The accumulator drifts from reality:** rejected API calls weren't subtracted from the accumulator.

## Build and link errors

| Error | Fix |
|---|---|
| `LNK2019` for an `mp*` function (Sim) | The API is missing from `MotoPlusSimLibrary.lib` → guard it with `#if defined(_MOTOPLUS_APP_SIMULATE)` |
| `C4996` (`strncpy`, `strtok`) as an error in Sim | `#define _CRT_SECURE_NO_WARNINGS` as the first line of the file |
| `LNK1104 cannot open ...exe` | A Sim exe is still running → kill it |
| Real build fails right away | No hardware key, or `MP_SDK_ROOT` isn't set (run `mpenv.bat` / restart VS) |
| A Real build "succeeds" but there are hidden warnings | mpBuilder hides them → run `ccpentium -Wall` directly (build-and-deploy.md) |
| Errors on `//` or mixed declarations | Use C89 style for GCC 4.3: declarations at the top of each block |
