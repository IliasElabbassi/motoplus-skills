# INFORM JOBs (.JBI) that cooperate with a MotoPlus app

## Contents
- How the JOB and the app cooperate
- JBI file anatomy
- Rules that avoid load errors
- Start/stop patterns
- SKILLSND prerequisites (alarm 4475)
- Control groups and concurrent JOBs (alarms 4474, 4524)
- Useful instructions
- Loading JOBs

## How the JOB and the app cooperate

The app **cannot move the robot on its own while a JOB owns it**. It can only add motion inside windows that the JOB opens:

| App API | Window the JOB must provide |
|---|---|
| `mpExRcsIncrementMove` | a `WAIT` instruction that is running in the JOB that owns the robot (e.g. `WAIT IN#(1)=ON T=10.00`); a `WAIT` inside a `CALL`ed JOB counts too |
| `mpMeiPutCorrPath` | a move instruction that is running (`MOVL`…), inside a session opened by `SKILLSND "<start cmd>"` |
| `mpMotTargetSend` | no JOB running at all |

So design the JOB and the app **together**: the JOB sets parameters, moves to the start pose, signals "start", opens the
window, signals "stop", then continues. Whatever the robot does outside the window (grippers, `TIMER`), the app
can't correct.

Consequences that are easy to miss:
- **Every instruction that is not the window is a gap.** Between two `WAIT`s the `SET` / `CALL` / `JUMP` lines refuse a
  few cycles each. Design the loop so the JOB spends its time *on* `WAIT`s, and have the app bridge short gaps
  (motion-control.md, "Refused steps").
- **A JOB on a `WAIT` cannot execute `DOUT`.** To act while the app keeps moving the robot, end the `WAIT` on the
  condition (an input, a variable the app sets), do the instant instruction, and `WAIT` again.
- **An absolute move after increment moves discards them** (the robot goes to the stored point). Either the JOB makes
  no absolute move during a session, or the app restarts its correction with each one (tracking.md).
- **Parameters the app reads only at boot** (e.g. the command source) take effect after a power cycle. If the JOB sets
  them, the sequence is: run the JOB once, power-cycle, run it again. Say so in the JOB's comments and the docs.

## JBI file anatomy

```
/JOB
//NAME MP_TRACK
//POS
///NPOS 1,0,0,1,0,0          <- counts: C (robot pulse), BC, EC, P, BP, EX
///TOOL 0
///POSTYPE PULSE
///PULSE
C00000=0,0,0,0,0,0          <- one Cnnnnn per motion step that uses a taught point
///POSTYPE BASE              <- or ROBOT / USER
///RECTAN
///RCONF 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
P00010=0.000,0.000,50.000,0.0000,0.0000,0.0000
//INST
///DATE 2026/01/01 00:00
///ATTR SC,RW
///GROUP1 RB1
NOP
...
END
```
Pulse positions are in pulses. Cartesian positions are in mm and degrees with 3 and 4 decimals. `///GROUP1 RB1` binds the JOB to robot 1.
A JOB **without a control group** (for a sub task) has no `///GROUP1` line and no positions: `///NPOS 0,0,0,0,0,0`
directly followed by `//INST`.

## Rules that avoid load errors

These come from real "Error in job data record" (3190) failures and from controller behaviour:

1. **Each `Cnnnnn` belongs to exactly one motion step.** A second `MOVJ` back home needs its own `C00001`, even with
   identical joint values. Reusing `C00000` makes the controller reject the file (error 3190 [4]).
2. **The `NPOS` counts must match** the `C`/`P` lines that follow.
3. **Declare only the positions the JOB uses.** A header that declared a `C00001` and a `P00070` the instructions never
   referenced was refused, with the error reported at the `END` line. An error at `END` points at the JOB as a whole
   (its position data), not at that line. When one header template serves several JOBs, derive a header per JOB.
4. **CRLF line endings** (the format of the controller's own files; keep it when you edit or generate), ASCII only.
5. **Comments** (`'text`) should stay short (≤ 32 chars) and use letters, digits, spaces and `: , . - = _`. Don't use non-ASCII text in the file.
6. Labels look like `*LABEL` (up to 8 chars on most controllers). `JUMP *LABEL`, `JUMP *LABEL IF D087=1`.
7. When the controller reports a line number `L:nnnn` for a load error, count the instruction lines **without `NOP` and labels**.
   This matched the bad step in the cases seen so far (treat it as a strong hint, not a guarantee).
8. Generate JOB variants from **one script** so a commented and an uncommented copy can't drift apart, and let the
   script enforce the comment rules. A no-comment copy is handy on the pendant; keep its instructions identical.
9. To find which line a controller rejects, **bisect**: load a known-good JOB plus one group of new lines at a time.
   Instructions verified to load this way: `SET Dnnn`, `IFTHENEXP`/`ENDIF`, `COMM`, `SKILLSND`, `PSTART`, `JUMP … IF`.
10. **Never edit or copy a vendor's JOBs** to work around a problem. Call the originals and adapt your own JOB;
    modified copies drift from the vendor's updates and their support stops at the first difference.

Run `python scripts/lint_jbi.py FILE.JBI [MORE.JBI ...]`. It checks rules 1–5, and when you pass the JOBs that call each
other together it also checks the control-group rules below.

## Start/stop patterns

**A. A D var as the command (no SKILLSND needed, works next to other apps):**
```
SET D046 1                   ' app: start
WAIT IN#(1)=ON T=10.00       ' increment-move window, timeout bounds it
SET D046 0                   ' app: stop and ramp down
```
The app's NORMAL task polls D046 and edge-detects 0→1 (start, reload params) and 1→0 (stop).
Downside: polling latency (about one poll period, e.g. 10–50 ms), and no handshake: the JOB doesn't know the app has
started. Take the first reading after power-up as the baseline, so a `1` left over from before the power cycle does not
start a session at boot. A stopped JOB leaves the flag at 1: let the JOB clear it at its top, and let the app's own
timeouts end the session.

**B. SKILLSND (needed for path correction):**
```
SKILLSND "TRACK_ON"
MOVL P010 V=50.0
MOVL P011 V=50.0             ' corrections apply during these moves
SKILLSND "TRACK_OFF"
```
The JOB **waits at `SKILLSND`** until the app calls `mpEndSkillCommandProcess`, so the receive task must answer quickly.
That wait is a real handshake: when the JOB continues, the app has started. The string arrives in `msg.cmd` (up to
256 chars). Parse it with your own tokenizer (`;`, `,` or space separated arguments are common: `"TRACK_ON,71"`).
SKILLSND is only the start/stop channel: it does not force path correction. A session can be started by SKILLSND and
still move the robot with increment moves on `WAIT`s. Stopping the JOB and moving the cursor or jogging ends the
session (`MP_SKILL_END`), which a D-var start cannot detect.

**C. An I/O handshake** (PLC style): `DOUT OT#(n) ON` / `WAIT IN#(m)=ON`, with the app reading and writing those addresses.

**D. A variable mailbox with a busy flag** (how vendor interface apps are commonly driven; no SKILLSND, has a handshake):
```
SET S099 "arg1;arg2"         ' arguments
SET I099 101                 ' command code
SET B099 1                   ' busy: the app polls this
WAIT B099=0                  ' the app does the work, then clears it
```
The app's NORMAL task polls the flag, executes, writes results to variables and clears the flag. Because the JOB sits on
a `WAIT` meanwhile, an increment-move corrector keeps moving the robot during the whole request. Wrap it in a small
JOB with `GETARG` and `CALL JOB:NAME ARGF"..."` to get a command-like interface.

Pass parameters by writing D vars in the JOB right before the start (`SET D004 100`) and have the app read them at
start. Document every variable number.

To run something only on the first pass of a loop (e.g. one approach move and one start command, then loop on the
measurement), use a flag variable the JOB clears at its top: `JUMP *SKIP IF D087=1` … `SET D087 1` / `*SKIP`.

## SKILLSND prerequisites (alarm 4475)

`SKILLSND` fails with **alarm 4475 "CANNOT EXECUTE JOB (NO ROBOT)"**, and `mpReceiveSkillCommand` returns −1 in the app,
unless all of these hold:

1. **The controller assigns the robot to the MotoPlus sensor API.** This is a controller parameter setting, and the
   MotoPlus manuals do not name it. On one YRC1000micro the fix was the robot parameters **`S3D257 = 16` and
   `S3D346 = 16`** (maintenance mode, management security level, then restart). Treat the numbers as a lead to confirm
   with Yaskawa for your controller and firmware, and expect DX200 to differ. No code change fixes 4475 while this is
   missing. On that testbed it was first attributed to a second MotoPlus app owning the channel and to the tag, and
   fixing a real task-slot problem (point 4) did not clear it either.
2. **The JOB has a robot (or external axis) in its control group** and runs as a normal JOB. A JOB without a control
   group gets 4475; a concurrent JOB gets **alarm 4524 "CANNOT EXECUTE INST (CONCUR JOB)"**.
3. **No `SLn` tag in a robot JOB.** The communication area is chosen automatically: `MP_SL_ID1` for an R1 JOB,
   `MP_SL_ID2` for an R2 JOB (for a coordinated JOB, the slave robot decides). The tags exist only for JOBs that
   control an external axis alone: `SKILLSND SL5 "…"` selects `MP_SL_ID1`, `SL6` selects `MP_SL_ID2`. In an R1 JOB,
   `SL5`/`SL6` gave 4475, and `SL1` gave **no alarm and no delivery** (it is not a MotoPlus area), which looks like
   success from the pendant.
4. **The app is actually listening** on that area: its receive task was created and it calls
   `mpReceiveSkillCommand(MP_SL_ID1, …)`.

Make this diagnosable from the pendant. Publish three telemetry values: the last receive return code (with distinct
values for "listening, nothing received yet" and "not listening"), a count of commands received, and a count of
refused receive attempts. Then a no-motion test JOB (`SKILLSND "…ON"`, `WAIT … T=3.00`, `SKILLSND "…OFF"`, see
`assets/jobs/MP_SKILL_TEST.JBI`) answers "does SKILLSND reach the app?" in one run: return code 0 and the count up by 2.
If a receive is refused at start-up but succeeds later, clear the receive fault so a session can start.

## Control groups and concurrent JOBs (alarms 4474, 4524)

`PSTART JOB:NAME SUB1` starts a JOB in a sub task, in parallel with the master. What the group rules allow:

| A JOB without a control group… | Result |
|---|---|
| `CALL`s, `JUMP`s to or `PSTART`s a JOB that has `///GROUP1 RB1` | **alarm 4474** ("wrong control group axis": the destination JOB's control group cannot be controlled) |
| executes `SKILLSND` | alarm 4475 (no robot) or 4524 (concurrent JOB) |
| sits on a `WAIT` | fine, but it is not a `WAIT` of the robot's JOB, so it opens no increment-move window |
| reads and writes variables and I/O, loops, counts | fine |

Vendor JOBs are usually declared with `///GROUP1 RB1` even when they only set variables, so a group-less sub task
cannot call them. Therefore: **the master JOB that owns the robot does everything that touches the robot or calls
robot JOBs; sub tasks do only variable and I/O logic.** If the goal is "keep correcting while the vendor request runs",
you usually don't need a sub task at all: the vendor JOB's own `WAIT` is the window (pattern D).

## Useful instructions

`SET`, `ADD`, `SUB`, `MUL`, `DIV` (variables) · `SETE P010 (3) 100000` sets element 3 (Z) of P010 in µm · `GETE` ·
`MOVJ` / `MOVL` / `MOVC` with `V=` (mm/s) or `VJ=` (%), `PL=` (positioning level 0–8) · `SFTON P070` / `SFTOF` (shift) ·
`WAIT IN#(n)=ON T=s` · `TIMER T=s` · `DOUT OT#(n) ON` · `IFTHENEXP cond` / `ENDIF` · `JUMP *L IF cond` · `CALL JOB:NAME` ·
`PAUSE` · `COMM` (comments out a line on newer controllers) · `ADVINIT` / `ADVSTOP` (advance look-ahead control, which matters for path correction) ·
`PSTART JOB:NAME SUB1` (start a JOB in sub task 1) · `INC D083` · `CLEAR I050 20` (zero 20 variables from I050) ·
`GETARG LS000 IARG#(1)` (read a `CALL … ARGF"…"` argument into a local variable) · `NWAIT` after a move's speed (the
next instructions run while the robot is still moving). `IFTHENEXP` needs language level EXPANDED.

## Loading JOBs

Copy the `.JBI` to a USB stick or SD card, then on the pendant go to `{EX. MEMORY} → {LOAD} → {JOB}`. On some controllers you can also use FTP/HSE.
If a loaded JOB doesn't match the file, delete the old JOB first. Test new JOBs in TEACH mode step by step at low speed,
then in PLAY at low override.
