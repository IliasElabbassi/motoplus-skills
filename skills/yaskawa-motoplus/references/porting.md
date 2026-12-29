# Porting between controllers

One codebase can target YRC1000, YRC1000micro, DX200 (and DX100 / FS100 with more guards). Recompile for each target with its
own config and hardware key.

## Known differences

| Topic | YRC1000 / YRC1000micro | DX200 | Action |
|---|---|---|---|
| `mpGetRtc()` return type | `float` (ms) | `int` (ms) | Always write `(double)mpGetRtc()` |
| Absolute-angle sign (parameter `S2C1350`) | micro: the angle direction always equals the pulse direction | can differ | Affects increment-move and angle/pulse conversions. Check the parameter on both and align it, or handle the sign in code |
| Project file (IDE) | `.yrcProj` / `.yrcmProj` | `.dnProj` | Rename, *Restore factory defaults* in the build settings, rebuild |
| RS-232C (`mpRs*`) | **absent** on micro | present | Keep it out of the portable core |
| `mpApplicationInfoNotify` | yes | yes | Guard for DX100 / FS100 and Sim |
| Interpolation cycle | a setting (2 ms measured on a micro, 4 ms in the manual examples) | a setting | **Measure at runtime**, never assume |
| Exported API set | depends on the firmware | depends on the firmware | Symbol-check every target, and keep to a proven set |
| SKILLSND / sensor-API assignment | needed robot parameters on one micro (`S3D257`, `S3D346` = 16; undocumented) | unknown | Ask Yaskawa for the equivalent before commissioning; run the no-motion SKILLSND test first. Keep a D-var start + increment-move fallback |
| Second MotoPlus app (vendor module) | coexisted on a micro | check the vendor's supported firmware list | Test early: both load, all tasks start |
| IDE / hardware key | SDK 2.0 or IDE 2.x | older IDE (no keyless Sim build) | A separate key per family. Watch for Sentinel driver version conflicts |

## Portable coding rules

- Put everything controller-specific behind `#if defined(DX200)` … or a small `platform.h`.
- Keep all control math in dependency-free headers, with host tests.
- Don't hard-code I/O addresses, variable numbers, cycle time, frame or tool. Make them parameters.
- Re-tune the gains and limits for each robot. A large high-inertia robot needs gentler accelerations than a small one.
