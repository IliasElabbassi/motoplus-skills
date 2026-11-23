---
name: yaskawa-motoplus
description: Builds Yaskawa MotoPlus applications from scratch. These are C programs that run inside a Motoman robot controller (YRC1000, YRC1000micro, DX200, DX100, FS100). The skill covers the SDK and project setup, the mpUsrRoot entry point and task priorities, real-time motion through the interpolation clock (mpExRcsIncrementMove, mpMeiPutCorrPath, mpMot*), SKILLSND and INFORM JOB integration, variables, I/O, sockets, the user watchdog, simulation and real builds, deploying the .out file, alarms and porting between controllers. Use it when the user mentions MotoPlus, motoPlus.h, mpUsrRoot, mp* APIs, a .out for a Yaskawa or Motoman controller, INFORM/JBI jobs that talk to a MotoPlus app, or real-time robot control on a Yaskawa controller.
license: MIT
compatibility: The code targets Yaskawa MotoPlus SDK 2.0 (Visual Studio add-on) or the MotoPlus IDE on Windows. Real controller builds need Yaskawa's Sentinel hardware key. The bundled Python scripts need Python 3.8 or later and no third-party packages.
metadata:
  version: "1.0.0"
  domain: industrial-robotics
---

# Yaskawa MotoPlus application development

MotoPlus is Yaskawa's C SDK for code that runs **on the robot controller's CPU**, as VxWorks tasks beside the
system software. It is not a PC library and it does not talk to the robot over a protocol: you build one `.out` module,
load it onto the controller, and it calls `mp*` APIs directly. A mistake can cause real motion, so be careful about
correctness and safety.

## Mental model (read this first)

- There is **no `main()`**. The entry point is `mpUsrRoot(int arg1 … int arg10)`. It creates the worker tasks with
  `mpCreateTask`, then must **end quickly** with the macro `mpExitUsrRoot;`. It runs at high priority.
- Every source file starts with `#include "motoPlus.h"`.
- **The interpolation cycle is the real-time heartbeat.** A task created at `MP_PRI_IP_CLK_TAKE` calls
  `mpClkAnnounce(MP_INTERPOLATION_CLK)` in a loop and gets woken once per cycle. The manual examples use **4 ms**, but the cycle is a
  controller setting: a YRC1000micro has been measured at **2 ms**. **Never hard-code the cycle.** Measure it at startup
  (see [references/realtime-and-tasks.md](references/realtime-and-tasks.md)).
- There are only four task priorities, and their **slots are shared by every MotoPlus app on the controller**:
  `MP_PRI_IO_CLK_TAKE` 1, `MP_PRI_IP_CLK_TAKE` 1, `MP_PRI_TIME_CRITICAL` 1, `MP_PRI_TIME_NORMAL` 3.
  If a slot is already taken, `mpCreateTask` returns −1. Always check the return value.
- The three high priorities run above the pendant (man-machine) task. If they hog the CPU, the controller raises
  **alarm 4479 and turns servo power off**. Keep cycle tasks to a few microseconds and put the slow work in NORMAL tasks.
- Units are integers everywhere: **µm (0.001 mm)** for linear values, **0.0001°** for angles, **pulses** for joints.
- The controller does **not** check that your motion is safe. Clamping, envelopes, freshness checks and the stop
  behaviour are your job.

## Default architecture

Start from this layout unless the user's requirements clearly call for something else:

| Task | Priority | Does | Must never |
|---|---|---|---|
| `mpUsrRoot` | (system) | init globals, create semaphores and tasks, check the return codes, `mpExitUsrRoot` | loop or block |
| Supervisor | `MP_PRI_TIME_NORMAL` | create and start the user watchdog, read params (D vars), read inputs, compute targets, raise faults, publish telemetry | — |
| Command receiver (optional) | `MP_PRI_TIME_NORMAL` | `mpReceiveSkillCommand` → parse → set flags → `mpEndSkillCommandProcess` | do slow work |
| Corrector | `MP_PRI_IP_CLK_TAKE` | `mpClkAnnounce`, clear the watchdog, apply one bounded step (`mpExRcsIncrementMove` or `mpMeiPutCorrPath`) | var/IO access, sockets, strings, semaphores, printf, float, blocking |

Hand-off between tasks: use single-writer `volatile` scalars for per-cycle values. Use a **double buffer + index flip**
for any multi-word snapshot the cycle task reads. Use a binary semaphore only between NORMAL tasks. Never take a semaphore
in the cycle task.

## Workflow: new app from scratch

Copy this checklist and track your progress:

```
- [ ] 1. Pin down the requirements (questions below)
- [ ] 2. Set up the toolchain and project (SDK 2.0 template)
- [ ] 3. Copy the templates from assets/templates/ and rename them
- [ ] 4. Implement the pure logic in a dependency-free header + host tests
- [ ] 5. Wire up the MotoPlus tasks; compile the Sim config (no key needed)
- [ ] 6. Real build; run scripts/check_out_symbols.py on the .out
- [ ] 7. Write the INFORM JOB; run scripts/lint_jbi.py on it
- [ ] 8. Deploy, check that $B051 = 0, test at low speed with telemetry
```

**1. Requirements.** Get these answers before you write motion code: the controller model and system software version
(YAS…/YBS…), the robot and control group (R1?), and **the motion strategy**: does the app correct a taught path during
`MOVL`, move the robot while the JOB waits, or generate the motion on its own (see the table below)? Also ask how the
data arrives (I/O, M registers, D/P vars written by another device, a socket) and at what rate, the frame (base, robot or user)
and units, the limits (maximum speed, per-cycle step, envelope), what to do when data goes stale, how the JOB starts and stops the
app (SKILLSND or a D var or an input), and whether any **other MotoPlus app** is loaded (task slots, SKILLSND channel).

**2. Toolchain.** See [references/build-and-deploy.md](references/build-and-deploy.md). Create the project from the
SDK's *MotoPlusApp* template in Visual Studio. Don't write the `.vcxproj` by hand: `mpBuilder.exe` parses it.

**3. Templates.** Start from [assets/templates/mpMain.c](assets/templates/mpMain.c). It is a complete,
compilable 3-task skeleton with the watchdog, SKILLSND or D-var start/stop, a bounded increment-move corrector and alarms.
Also copy [assets/templates/mp_control.h](assets/templates/mp_control.h) (pure integer math) and
[assets/templates/test/mp_control_test.c](assets/templates/test/mp_control_test.c) (host tests).

**4. Pure logic first.** Put the control math (clamps, ramps, filters, prediction) in a header that does **not**
include `motoPlus.h`, so a PC compiler can test it with no robot. Run the tests after every change to that header.

**5. Build loop.**
`msbuild <App>.vcxproj /t:Build /p:Configuration="B_Sim_Debug_YRC1000micro" /p:Platform=Win32`
The Sim configs need no hardware key and catch most compile errors.

**6. Real build and symbol check.** Build with the `*_Real_*` config (the key must be plugged in), then **run**
`python scripts/check_out_symbols.py <App>.out` before every deploy. If the controller doesn't export one of the
symbols, the whole app fails to load (alarm 1020). Typical cause: `long long` division pulls in `__divdi3`.

**7. JOB.** See [references/inform-jobs.md](references/inform-jobs.md) and [assets/jobs/](assets/jobs/). **Run**
`python scripts/lint_jbi.py <JOB>.JBI` before you copy the file to the controller.

**8. Deploy and test.** Follow the deploy steps in build-and-deploy.md. Bring-up order: app loads → tasks start →
telemetry looks right with motion disabled → tiny step limit at low speed → raise the limits one at a time.

## Choosing the motion API

| The JOB is… | Use | Applied only while… | Notes |
|---|---|---|---|
| sitting on a `WAIT`, and the app moves the robot from where it stands | `mpExRcsIncrementMove` (`MP_EXPOS_DATA`) | the JOB executes `WAIT` | **No SKILLSND needed.** Returns −1 when the JOB is not on a WAIT. Simplest and most robust default |
| running taught `MOVL`s, and the app offsets the path (seam/conveyor tracking) | `mpMeiPutCorrPath(MP_SL_ID1, MP_POS_DATA*)` | a move instruction is executing | Needs the SKILLSND channel. The corrections **accumulate** |
| not running (the app is the only motion source) | `mpMotStart` + `mpMotTargetSend` | PLAY mode, servo on, no JOB running | Buffered targets |
| any, for a one-off "go there" from a NORMAL task | `mpMOVL` / `mpMOVJ` / `mpIMOV` | — | Blocking. Never call it from a cycle task |

Per-cycle data is one-shot: call the API **every cycle** while you move, and **clamp every step**. Speed is
step/cycle: at 4 ms, 40 µm/cycle = 10 mm/s, and at 2 ms it is 20 mm/s. Details, struct setup and the frames
(`MP_INC_BF_DTYPE`, `MP_CORR_BF_DTYPE`, …) are in [references/motion-control.md](references/motion-control.md).

## Hard rules (the ones that break real systems)

1. Check `mpCreateTask` < 0 and raise an alarm (`mpSetAlarm(8000..8999, "TEXT", sub)`), because otherwise a task can be missing without any visible sign.
2. Don't use `malloc`, VLAs or big local arrays (each task has a fixed stack of about 40 KB; pass `MP_STACK_SIZE`). Use static buffers.
3. C89 style for the GCC 4.3 VxWorks toolchain: declarations at the top of each block, `/* */` comments.
4. Don't use 64-bit division or modulo (`__divdi3` / `__moddi3` are not exported). Keep `float`/`double` out of the cycle task.
5. Create the user watchdog in a NORMAL task and clear it from the cycle task. When it expires, the controller turns servo power off.
6. Gate every socket `mpRecv` with `mpSelect` and a timeout. Close every socket you open (there are at most 20).
7. Only use APIs that the target controller exports. A function can exist in the headers and still be missing on the controller
   (e.g. `mpClkGetPeriod` and `mpStopWatch*` failed to load on one YRC1000micro). Compare the `.out` symbols with the last build that loaded.
8. Guard APIs that are Real-only or missing from the Sim library with `#if defined(_MOTOPLUS_APP_SIMULATE)`.
9. Put configurable values in D variables or parameters so they can be tuned on site without recompiling. Document each one.
10. Software limits **add to** the cell's safety-rated stops but never replace them. Test the stop path deliberately.

## Reference files (load as needed)

| File | Read when |
|---|---|
| [references/realtime-and-tasks.md](references/realtime-and-tasks.md) | Designing tasks, priorities, which API each priority may call, hand-off, measuring the cycle |
| [references/motion-control.md](references/motion-control.md) | Writing the corrector or the target stream, choosing frames and units, the control law, the stop ramp |
| [references/api-cheatsheet.md](references/api-cheatsheet.md) | Exact signatures, structs, constants, variable types, I/O address map |
| [references/inform-jobs.md](references/inform-jobs.md) | Writing or debugging the JBI JOB, SKILLSND, the JOB↔app handshake |
| [references/communication.md](references/communication.md) | Reading data from vision/PLC: registers, I/O, D/P variables, sockets |
| [references/build-and-deploy.md](references/build-and-deploy.md) | Installing the SDK, build configs, hardware key, command-line builds, loading onto the controller, MotoSim |
| [references/safety-and-robustness.md](references/safety-and-robustness.md) | The watchdog, fault handling, envelopes, stale data, the bring-up test plan |
| [references/troubleshooting.md](references/troubleshooting.md) | An alarm code, an app that won't load, a SKILLSND error, link errors, the robot not moving |
| [references/porting.md](references/porting.md) | Moving between YRC1000 / YRC1000micro / DX200 / DX100 / FS100 |

## Scripts

- `scripts/check_out_symbols.py <app.out> [--nm PATH] [--baseline OLD.out]`: lists the unresolved symbols of the `.out`,
  flags the ones known to fail (libgcc helpers, APIs that some controllers don't export), and with `--baseline` lists the symbols that
  the last build known to load didn't need. **Run** it before every deploy.
- `scripts/lint_jbi.py <JOB.JBI>...`: checks a JOB file for CRLF line endings, an `NPOS` count that doesn't match the
  positions, a `Cnnnnn` used by two motion steps (error 3190), unsafe comment characters, and lines that are too long. **Run** it before you load.

## Authoritative sources

Yaskawa's manuals are the source of truth. The skill paraphrases them and cites document numbers so you can check
(e.g. YRC1000micro: Reference/API **HW1484530**, Programmer's **HW1484526**, User's **HW1484528**; SDK 2.0 **HW2481152**;
YRC1000: HW1483602 / HW1483598 / HW1483600; DX200: HW1481951 / HW1482095 / HW1481949). The SDK sample projects
(`HelloWorld`, `IncrementMove`, `SensorCtrl`, `UserVariableAccess`, `VariableIOCtrl`, `UserWatchDog`, `MultiTaskCtrl`,
`Kinematics`) are the best starting points for each topic. If the user has the manuals or the SDK headers locally, grep
them to confirm an exact signature before you rely on it.
