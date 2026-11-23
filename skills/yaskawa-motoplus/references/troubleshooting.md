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
| **1020 [5]** (with 4207 / 1050 after it) | Unresolved symbol at load | The `.out` calls a function the controller doesn't export (64-bit division helpers, an API missing on this firmware) → `check_out_symbols.py`, remove it |
| **4479** | MotoPlus MM task watchdog | A high-priority task hogged the CPU → move the work to NORMAL, check for loops without `mpClkAnnounce` / `mpTaskDelay` |
| **4475** | Robot not defined as using the MotoPlus sensor API (on `SKILLSND`) | No task receives on that SL_ID, the receive task wasn't created (slot taken), or the sensor channel is assigned to another app → check `mpCreateTask` and the receive return codes, use D-var start/stop + increment move, or ask Yaskawa for the parameter that assigns the channel |
| **3190 [4]** | Error in job data record (on JOB load) | The same `Cnnnnn` is used by two motion steps, or NPOS doesn't match → `lint_jbi.py` |
| **8000–8999** | Your own user alarms | Look up the subcode in your fault table |
| `$B051 ≠ 0` | App not loaded | See 1020 and the option setting `MotoPlus FUNC. = USED` |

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
| Increment move returns −1 | The JOB isn't on a `WAIT` (it is already past it, or the timeout expired) |
| Increment move returns −2 | The JOB isn't running (PLAY start) |
| Path correction has no effect | No move instruction is running, SKILLSND never reached the app, wrong SL_ID, or the axis mask is 0 |
| Nothing at all | Is the app's "tracking on" flag set? Is the data fresh? Is the step clamped to 0? Is the fault flag set? Look at the telemetry |
| SKILLSND hangs the JOB | The receive task doesn't call `mpEndSkillCommandProcess`, or it is blocked |

## The robot moves wrong (speed, direction, offset)

- **2× too fast or too slow:** the assumed cycle (4 ms) differs from the real one (often 2 ms). Measure it and scale the per-cycle limits.
- **Moves the wrong way:** a sign error in the frame or axis mapping, a conveyor direction parameter, or on DX200 the absolute-angle sign parameter (see porting.md).
- **Constant offset at every position:** the tool/TCP definition differs between the data and the robot (e.g. a pose stored with tool 0).
- **Offset that depends on position:** calibration error (hand-eye or user frame), not the app.
- **Offset that grows with target speed:** latency is not compensated → measure the delay from capture to data and predict ahead.
  Don't tune a latency parameter to hide a static offset: fix the static offset first.
- **Jerky start or overshoot:** add an acceleration limit, a braking limit and feed-forward (see motion-control.md).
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
