# Toolchain, build and deployment

## Contents
- Two toolchains
- Hardware key (dongle) and what it gates
- Creating a project
- Build configurations
- Command-line builds
- Real-build checks (warnings, unresolved symbols)
- Simulation builds and MotoSim EG-VRC
- Enabling MotoPlus and loading the app on the controller
- Online download, copy protection, recovery

## Two toolchains

| | MotoPlus SDK 2.0 (preferred) | MotoPlus IDE (standalone) |
|---|---|---|
| Form | Visual Studio 2017/2019/2022 add-on (install VS **first**) | Eclipse-like IDE (`.msi`) |
| Targets | YRC1000, YRC1000micro (+ DX200/DX100/FS100 configs in recent versions) | per-controller IDE versions (DX200 uses an older IDE) |
| Sim build without key | **Yes** | No (the key is checked when the IDE starts) |
| Project file | `.vcxproj` | `.yrcProj` (YRC1000), `.yrcmProj` (micro), `.dnProj` (DX200) |

The Real compiler is GCC (4.3.3 for VxWorks 6.9 on YRC1000-class controllers, `ccpentium`), driven by `mpBuilder.exe`, and the
output is a static VxWorks ELF module `<Project>.out`. The SDK installs under
`C:\Program Files (x86)\YASKAWA\MotoPlus SDK 2.0\` with `Real_<ctrl>\` and `Sim_<ctrl>\` header and lib trees, and it sets
the environment variable `MP_SDK_ROOT`.

## Hardware key (dongle) and what it gates

| Activity | Key? | Controller? |
|---|---|---|
| Install, edit, read headers and samples | no | no |
| **Sim build** (`*_Sim_*`) | **no** | no |
| Real build → `.out` | **yes** (Sentinel USB key) | no |
| Load, run, debug | no | yes |

Each controller family needs its own key. Install the Sentinel driver **before** you plug the key in. Don't install a newer Sentinel
driver on a PC that also runs an older IDE that needs an older driver (check the IDE's release notes).

## Creating a project

In VS: *New Project → MotoPlusApp* (or *MotoPlusLib* for a library). The template creates the `.vcxproj` with all
configs, `mpMain.c`, and `mpenv.bat`. **Keep that generated `.vcxproj`**, because `mpBuilder` parses it for Real builds.
- To add a source file, add **one** `<ClCompile Include="x.c" />` line. That covers Sim and Real. Headers need no entry.
- Use one `.vcxproj` per folder.
- Keep `#define _CRT_SECURE_NO_WARNINGS` as the **first line** of files that use `strncpy` / `strtok` (MSVC Sim build).

## Build configurations

Typical names (prefix letter = controller family):

| Config | Output |
|---|---|
| `A_Real_YRC1000`, `B_Real_YRC1000micro`, `C_Real_DX200`, `D_Real_DX100`, `E_Real_FS100` | `<cfg>\<Project>.out` (Makefile project → mpBuilder) |
| `A_Sim_Debug/Release_YRC1000`, `B_Sim_Debug/Release_YRC1000micro` | `<Project>.exe` (MSVC, links `MotoPlusSimLibrary.lib`) |

Predefined macros: Real = `_MOTOPLUS_APP_REAL`, `_WRS_KERNEL`, `<CTRL>` (e.g. `YRC1000micro`, `DX200`);
Sim = `_MOTOPLUS_APP_SIMULATE`. Use them to guard code that only works on one side.

## Command-line builds

From a Developer Command Prompt, or any shell with `msbuild` on the PATH:
```
msbuild App.vcxproj /t:Build   /p:Configuration="B_Sim_Debug_YRC1000micro" /p:Platform=Win32
msbuild App.vcxproj /t:Rebuild /p:Configuration="B_Real_YRC1000micro"      /p:Platform=Win32
```
`LNK1104 cannot open App.exe` means a Sim exe is still running, so kill it first.

## Real-build checks

- **mpBuilder hides compiler warnings.** For a full warning pass, call GCC directly, for example (YRC1000micro):
  ```
  set WIND_BASE=%MP_SDK_ROOT%Real_YRC1000micro\mpbuilder
  ccpentium -c -Wall -Wextra -std=gnu89 -DYRC1000micro -D_MOTOPLUS_APP_REAL -D_WRS_KERNEL ^
            -DMOTOPRO_SUP_API_REV=3 -I"%MP_SDK_ROOT%Real_YRC1000micro\latest\inc" mpMain.c -o NUL
  ```
  (`ccpentium` lives under `mpbuilder\gnu\<ver>\x86-win32\bin`.)
- **Unresolved symbols:** `nmpentium -u App.out` (under `mpbuilder\utilities-*\x86-win32\bin`) lists what the controller must
  provide. Everything must be an exported `mp*` API or a basic C library function (`memcpy`, `memset`, `str*`, `sprintf`…).
  **No libgcc is linked**, so `__divdi3`, `__moddi3`, `__udivdi3`, `__umoddi3` (64-bit division) fail to load. Run
  `python scripts/check_out_symbols.py App.out --baseline LastGood.out` and treat **new** symbols as a risk until a load proves them.

## Simulation builds and MotoSim EG-VRC

- The Sim `.exe` is **not standalone**: it is a client of MotoSim EG-VRC's virtual controller. Run on its own, it just blocks.
  Only a few APIs (semaphores, message queues, task delay, watchdog, stopwatch, Winsock) are implemented locally.
- Some APIs declared in the Sim headers are **missing from the Sim library** → `LNK2019` (examples: `mpGetCounterPulse`,
  `mpGetAnalogInput`, `mpRs*`, `mpTool*`, force-control APIs). Some appear only in the Real headers (`mpClkGetPeriod`). Guard them:
  ```c
  #if defined(_MOTOPLUS_APP_SIMULATE)
      cnt = simulatedCount();
  #else
      mpGetCounterPulse(ch, &cnt, MP_ASYNC_CT_PULSE);
  #endif
  ```
- To run closed-loop on a PC, put the Sim exe in the cell's `APPLICATION\MotoPlusApps\` folder and register it in the cell's
  `APPLICATION\MotoPlus.ini` (see the SDK 2.0 user's manual, HW2481152).

## Enabling MotoPlus and loading the app on the controller

1. **Enable the option once:** boot into MAINTENANCE mode (hold `{MAIN MENU}` at power-up) → security MANAGEMENT mode →
   `{SYSTEM} → {SETUP} → OPTION FUNCTION → MotoPlus FUNC. = USED`.
2. **Load the app:** MAINTENANCE mode → `{MotoPlus APL.}` → `{DEVICE}` (SD/USB) → `{FOLDER}` → `{LOAD (USER APPLICATION)}` →
   pick the `.out`. Delete old apps through `{FILE LIST}` / `{DELETE}` (one `.out` of yours at a time).
3. **Reboot normally.** The app starts at every power-up.
4. **Check:** `$B051 == 0` (load OK), no alarm 1020, your heartbeat or telemetry variable updates, and every task started.
5. Changing the app means a maintenance-mode reload and a reboot. Parameters read only at boot need a power cycle.
6. **Controller parameters are part of the deployment.** Some functions need a parameter set once per controller
   (maintenance mode, management security level): `SKILLSND` needs the robot assigned to the MotoPlus sensor API
   (inform-jobs.md), online download needs `S2C1113`. List them in the installation notes with the original values, change
   only those, and restore anything changed while investigating.
7. A vendor's MotoPlus module already on the controller stays installed. Don't delete it to make room; check that both
   load (`{FILE LIST}` shows both) and that your tasks all started.

**Working around the hardware key.** Only the PC with the key can produce a `.out`, so source and controller drift
apart. Keep the everyday loop keyless (Sim build + host tests + the GCC warning pass), batch the changes for each key
session, give every Real build a build number that the app publishes in telemetry, and note in the docs which build
introduced which feature. Keep the last `.out` that loaded as the baseline for `check_out_symbols.py`.

## Online download, copy protection, recovery

- **Online download:** a debug-only shortcut that sends the `.out` over Ethernet from the IDE. It needs a controller parameter
  (`S2C1113 = 1` on YRC1000-class controllers) and the right media. Put the parameter back for production.
- **Debug output:** `printf` / `puts` go to the MotoPlus console (Telnet / monitor), from NORMAL tasks only. For high-priority tasks,
  write values to D vars instead.
- **Copy protection:** define `long mpCopyProtectActive(void){ return ON; }`, read the controller's serial file
  (`MPSERIAL.DAT`), generate `<App>.KEY` in the IDE and load it with the app. The app refuses to start without it.
- **Recovery from a crashing app:** in MAINTENANCE mode → `{MotoPlus APL.}` → `{MotoPlus FUNC. SETTING}`, turn off
  "APPLI. AUTOSTART AT POWER ON", or delete the app.
