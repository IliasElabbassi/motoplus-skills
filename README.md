# MotoPlus Skills

An [Agent Skill](https://agentskills.io) that teaches AI coding agents (Claude Code, Codex, Cursor, Gemini CLI,
GitHub Copilot and others) how to build **Yaskawa MotoPlus** applications from scratch. These are C programs that run
inside a Motoman robot controller (YRC1000, YRC1000micro, DX200, DX100, FS100).

> **Unofficial.** This project is not affiliated with or endorsed by Yaskawa Electric Corporation. "Yaskawa",
> "Motoman" and "MotoPlus" are trademarks of their owners. The skill contains no SDK files, headers or manual text.
> It paraphrases public behaviour and points to the official document numbers. You need a licensed MotoPlus SDK
> to build anything.

> **Safety.** MotoPlus code moves real industrial robots. Everything an agent produces with this skill must be
> reviewed by a qualified engineer and tested at low speed, inside a cell protected by safety-rated stop circuits.

## What the agent learns

| Area | Content |
|---|---|
| Mental model | `mpUsrRoot`, VxWorks tasks, the interpolation clock, shared priority slots, units, and the JOB states in which the controller accepts an app's motion |
| Architecture | Supervisor / command receiver / corrector task split, hand-off patterns, which APIs each priority may call |
| Motion | `mpExRcsIncrementMove`, `mpMeiPutCorrPath`, `mpMot*`, `mpMOVL`: when to use each, structs, frames, a bounded control law with acceleration and braking limits, refused steps, absolute moves vs. accumulated correction |
| Tracking | Following a moving part from slow, delayed measurements: prediction, latency, fold-in vs. re-anchor, following between measurements, tuning order |
| INFORM JOBs | JBI file anatomy, D-var, SKILLSND and mailbox start/stop patterns, SKILLSND prerequisites, sub tasks and control groups, rules that avoid load errors |
| Data I/O | D/P variables, M registers, the I/O address map, sockets, sequence counters, vendor interface modules, telemetry, a PC monitor over the Ethernet server |
| Build and deploy | SDK 2.0 vs IDE, hardware key, Sim vs Real configs, command-line builds, symbol checks, loading on the controller |
| Safety | User watchdog, fault and alarm policy, a safeguards checklist, the bring-up test plan |
| Troubleshooting | Alarms 1020 / 4479 / 4475 / 4474 / 4524 / 3190 and "the robot does not move / moves wrong" diagnostics |
| Porting | Differences between YRC1000(micro) and DX200 |

Bundled resources:

- `assets/templates/mpMain.c`: a complete 3-task skeleton (watchdog, measured cycle time, edge-triggered D-var or
  SKILLSND start/stop, bounded increment-move or path-correction corrector that keeps its speed over short refusals,
  alarms, telemetry with SKILLSND diagnostics and a build number). It compiles cleanly with MotoPlus SDK 2.0
  (Sim build and the Real GCC with `-Wall -Wextra`).
- `assets/templates/mp_control.h` + `test/mp_control_test.c`: dependency-free integer control math with host tests (39 checks).
- `assets/jobs/*.JBI`: matching INFORM JOBs for the increment-move and path-correction modes, and a no-motion
  SKILLSND check.
- `scripts/check_out_symbols.py`: finds unresolved symbols in a `.out` that will make the controller refuse to load it.
- `scripts/lint_jbi.py`: catches JBI mistakes (NPOS, reused or unused `Cnnnnn`, SKILLSND tags, control-group
  violations across JOBs, line endings) before you load the files.

## Install

### Claude Code (plugin marketplace)

```
/plugin marketplace add your-org/motoplus-skills
/plugin install yaskawa-motoplus@motoplus-skills
```

### Any agent, with the `skills` CLI

```
npx skills add your-org/motoplus-skills            # current project
npx skills add your-org/motoplus-skills -g         # all projects
```

### Manual copy

Copy `skills/yaskawa-motoplus/` into your agent's skills folder:

| Agent | Project | User (global) |
|---|---|---|
| Claude Code | `.claude/skills/` | `~/.claude/skills/` |
| Codex | `.agents/skills/` | `~/.agents/skills/` |
| Cursor | `.agents/skills/` | `~/.cursor/skills/` |
| Gemini CLI | `.agents/skills/` | `~/.gemini/skills/` |
| GitHub Copilot | `.agents/skills/` | `~/.copilot/skills/` |
| OpenCode | `.agents/skills/` | `~/.config/opencode/skills/` |

On claude.ai, zip the `yaskawa-motoplus` folder and upload it under *Settings → Capabilities → Skills*.

## Usage

The skill loads automatically when a request mentions MotoPlus, `mpUsrRoot`, `mp*` APIs, a `.out` for a Yaskawa
controller, or INFORM jobs that talk to a MotoPlus app. Example prompts:

- "Create a MotoPlus app for a YRC1000micro that follows an offset from D variables while my JOB waits."
- "My app loads on the controller but SKILLSND raises alarm 4475. Help me debug it."
- "Port this MotoPlus project from YRC1000micro to DX200."
- "Check this JBI file before I load it."

Run the scripts yourself:

```
python skills/yaskawa-motoplus/scripts/check_out_symbols.py path/to/App.out --baseline path/to/LastGood.out
python skills/yaskawa-motoplus/scripts/lint_jbi.py path/to/JOB.JBI
```

## Repository layout

```
.claude-plugin/marketplace.json      Claude Code marketplace manifest
skills/yaskawa-motoplus/
  SKILL.md                           entry point (frontmatter + core workflow)
  references/                        detailed topics, loaded on demand
  assets/templates/                  C skeleton, control math, host tests
  assets/jobs/                       example INFORM JOBs
  scripts/                           symbol checker, JBI linter (Python 3, stdlib only)
evals/evals.json                     prompts for checking the skill's behaviour
```

The skill follows the [Agent Skills specification](https://agentskills.io/specification): the `name` matches the folder,
the description says what the skill does and when to use it, the body stays under 500 lines, and the reference files sit
one level deep from `SKILL.md`.

## Changes

**1.1.0** adds what a vision-guided conveyor-tracking project on a YRC1000micro taught, next to a vision vendor's own
MotoPlus module:

- `SKILLSND` and alarm 4475: the controller must assign the robot to the MotoPlus sensor API (undocumented robot
  parameters on that controller), the `SLn` tag rules, and a no-motion test JOB with receive diagnostics.
- Where increment moves are accepted (also a `WAIT` inside a called JOB), what refuses them, and how to keep the robot
  moving through short refusals.
- Absolute moves discard increment moves; path-correction shifts persist for the session.
- Sub tasks and control groups: alarms 4474 and 4524, and why robot work stays in the master JOB.
- A new reference, `references/tracking.md`: prediction from delayed measurements, fold-in vs. re-anchor, tuning order.
- JBI rule: declare only the positions the JOB uses. The linter now checks it, plus SKILLSND tags and control groups.
- Template: edge-triggered start, keep-speed over refusals, SKILLSND diagnostics and a build number in telemetry.

## Contributing

Corrections from real controllers are the most valuable contribution: an alarm with its actual cause, an API that does
or doesn't load on a given firmware, a JOB rule. Please include the controller model, the system software version
(e.g. YAS4.xx / YBS4.xx) and how you verified the fact. Keep `SKILL.md` short. Detail belongs in `references/`.

Before opening a PR:
- `python skills/yaskawa-motoplus/scripts/lint_jbi.py skills/yaskawa-motoplus/assets/jobs/*.JBI`
- compile and run `assets/templates/test/mp_control_test.c`
- if you have the SDK, build `assets/templates/mpMain.c` in a Sim configuration

## License

[MIT](LICENSE)
