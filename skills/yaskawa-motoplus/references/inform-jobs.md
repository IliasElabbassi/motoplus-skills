# INFORM JOBs (.JBI) that cooperate with a MotoPlus app

## Contents
- How the JOB and the app cooperate
- JBI file anatomy
- Rules that avoid load errors
- Start/stop patterns
- Useful instructions
- Loading JOBs

## How the JOB and the app cooperate

The app **cannot move the robot on its own while a JOB owns it**. It can only add motion inside windows that the JOB opens:

| App API | Window the JOB must provide |
|---|---|
| `mpExRcsIncrementMove` | a `WAIT` instruction that is running (e.g. `WAIT IN#(1)=ON T=10.00`) |
| `mpMeiPutCorrPath` | a move instruction that is running (`MOVL`…), usually after `SKILLSND "<start cmd>"` |
| `mpMotTargetSend` | no JOB running at all |

So design the JOB and the app **together**: the JOB sets parameters, moves to the start pose, signals "start", opens the
window, signals "stop", then continues. Whatever the robot does outside the window (grippers, `TIMER`), the app
can't correct.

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

## Rules that avoid load errors

These come from real "Error in job data record" (3190) failures and from controller behaviour:

1. **Each `Cnnnnn` belongs to exactly one motion step.** A second `MOVJ` back home needs its own `C00001`, even with
   identical joint values. Reusing `C00000` makes the controller reject the file (error 3190 [4]).
2. **The `NPOS` counts must match** the `C`/`P` lines that follow.
3. **CRLF line endings**, ASCII only.
4. **Comments** (`'text`) should stay short (≤ 32 chars) and use letters, digits, spaces and `: , . - =`. Don't use non-ASCII text in the file.
5. Labels look like `*LABEL` (up to 8 chars on most controllers). `JUMP *LABEL`.
6. When the controller reports a line number `L:nnnn` for a load error, count the instruction lines **without `NOP` and labels**.
   This matched the bad step in the cases seen so far (treat it as a strong hint, not a guarantee).
7. Generate JOB variants from **one script** so a commented and an uncommented copy can't drift apart.

Run `python scripts/lint_jbi.py FILE.JBI`. It checks rules 1–4 and NPOS.

## Start/stop patterns

**A. A D var as the command (no SKILLSND needed, works next to other apps):**
```
SET D046 1                   ' app: start
WAIT IN#(1)=ON T=10.00       ' increment-move window, timeout bounds it
SET D046 0                   ' app: stop and ramp down
```
The app's NORMAL task polls D046 and edge-detects 0→1 (start, reload params) and 1→0 (stop).
Downside: polling latency (about one poll period, e.g. 10–50 ms).

**B. SKILLSND (needed for path correction):**
```
SKILLSND "TRACK_ON"
MOVL P010 V=50.0
MOVL P011 V=50.0             ' corrections apply during these moves
SKILLSND "TRACK_OFF"
```
The JOB **waits at `SKILLSND`** until the app calls `mpEndSkillCommandProcess`, so the receive task must answer quickly.
If no app receives on that channel, or the robot's sensor function is assigned elsewhere, the controller raises
**alarm 4475**. The string arrives in `msg.cmd` (up to 256 chars). Parse it with your own tokenizer (`;`, `,` or space separated
arguments are common: `"TRACK_ON,71"`).

**C. An I/O handshake** (PLC style): `DOUT OT#(n) ON` / `WAIT IN#(m)=ON`, with the app reading and writing those addresses.

Pass parameters by writing D vars in the JOB right before the start (`SET D004 100`) and have the app read them at
start. Document every variable number.

## Useful instructions

`SET`, `ADD`, `SUB`, `MUL`, `DIV` (variables) · `SETE P010 (3) 100000` sets element 3 (Z) of P010 in µm · `GETE` ·
`MOVJ` / `MOVL` / `MOVC` with `V=` (mm/s) or `VJ=` (%), `PL=` (positioning level 0–8) · `SFTON P070` / `SFTOF` (shift) ·
`WAIT IN#(n)=ON T=s` · `TIMER T=s` · `DOUT OT#(n) ON` · `IFTHENEXP cond` / `ENDIF` · `JUMP *L IF cond` · `CALL JOB:NAME` ·
`PAUSE` · `COMM` (comments out a line on newer controllers) · `ADVINIT` / `ADVSTOP` (advance look-ahead control, which matters for path correction).

## Loading JOBs

Copy the `.JBI` to a USB stick or SD card, then on the pendant go to `{EX. MEMORY} → {LOAD} → {JOB}`. On some controllers you can also use FTP/HSE.
If a loaded JOB doesn't match the file, delete the old JOB first. Test new JOBs in TEACH mode step by step at low speed,
then in PLAY at low override.
