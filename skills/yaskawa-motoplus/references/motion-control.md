# Motion control from a MotoPlus app

## Contents
- Units and speed arithmetic
- `MP_POS_TAG` fields
- Increment move (`mpExRcsIncrementMove`): the default
- Path correction (`mpMeiPutCorrPath`)
- Refused steps: undo them, but keep the speed
- Absolute moves, accumulated correction, and using both APIs
- Buffered targets (`mpMot*`)
- One-shot moves (`mpMOVL`, `mpMOVJ`, `mpIMOV`)
- A bounded control law that works
- Stop ramp and fault behaviour
- Reading the robot's position

## Units and speed arithmetic

| Quantity | Unit |
|---|---|
| X, Y, Z | 0.001 mm (µm) |
| Rx, Ry, Rz | 0.0001° |
| Joints | encoder pulses (or 0.0001° with the angle dtype) |
| `mpMot` speed | `vj` 0.01 %, `v` 0.1 mm/s, `vr` 0.1 °/s |

Speed = step per cycle ÷ cycle time. **At a 4 ms cycle, 1 µm/cycle = 0.25 mm/s; at 2 ms it is 0.5 mm/s.**
So 40 µm/cycle is 10 mm/s at 4 ms and 20 mm/s at 2 ms. Measure the cycle (see realtime-and-tasks.md) and derive
per-cycle limits from mm/s settings.

## `MP_POS_TAG` fields

`MP_GRP_POS_INFO { MP_POS_TAG pos_tag; long pos[MP_GRP_AXES_NUM]; }`, where `pos_tag.data[8]`:

| Index | Meaning |
|---|---|
| `data[0]` | Axis bitmask: bit0 = X/S … bit5 = Rz/T (`0x3F` = all six) |
| `data[2]` | Tool number (when the frame needs one) |
| `data[3]` | Data type / frame: increment move `MP_INC_PULSE_DTYPE 0x80`, `MP_INC_ANGLE_DTYPE 0x81`, `MP_INC_BF_DTYPE 0x90` (base), `MP_INC_RF_DTYPE 0x91` (robot), `MP_INC_TF_DTYPE 0x92` (tool), `MP_INC_UF_DTYPE 0x93` (user). Path correction: `MP_CORR_BF/RF/TF/UF_DTYPE` 0x90–0x93 |
| `data[4]` | User frame number (with UF dtypes) |

`ctrl_grp` is a bitmask of control groups: `0x01` = R1. Leave `m_ctrl_grp` / `s_ctrl_grp` at 0 unless you use synchronised motion.
Choose the **frame that matches your data**. When the target comes from a fixed camera calibrated to the robot, use base (BF).
On a robot mounted on a track, BF and RF differ, so match the frame that the calibration used.

## Increment move: the default

`int mpExRcsIncrementMove(MP_EXPOS_DATA *src_p);`, called from the IP-clock task, once per cycle.

- It moves the robot **from where it is** by the increment you give, like a jog, and works **only while the JOB of the
  target control group executes a `WAIT`**. It needs no SKILLSND, so it is the most portable choice.
- **Which `WAIT` counts:** any `WAIT` of the JOB that owns the robot, including a `WAIT` inside a JOB it `CALL`ed
  (observed on a YRC1000micro: the robot kept following during a vendor JOB's `WAIT B099=0`). A `WAIT` in a concurrent
  JOB that has no control group is not a `WAIT` of the robot's JOB, so don't rely on it.
- Everything else refuses the step: `MOVL`, `TIMER`, and the instant instructions (`SET`, `CALL`, `JUMP`, `DOUT`)
  between two `WAIT`s. See "Refused steps" below.
- HOLD, emergency stop or a mode change stops the correction with the JOB; it resumes when the JOB restarts.
- The older `mpMeiIncrementMove(sl_id, …)` does the same but **needs a SKILLSND first** as well as the `WAIT`. Prefer the
  `mpExRcs` version.
- It returns `0` OK, or a negative error: `E_EXRCS_IMOV_UNREADY (-1)` no WAIT in progress, `E_EXRCS_NOT_UNDER_START (-2)` JOB not
  started, `-3` bad control group, `-4/-5/-6/-7` bad axis mask / tool / dtype / user frame, `-8` jog in progress, `-9` a move
  instruction is busy, `-13` the group is used by another source.
- **If a call is rejected, the robot did not move.** If you keep an "applied so far" accumulator, undo that cycle's
  step when the return value is not 0, or the accumulator drifts away from reality.

```c
static MP_EXPOS_DATA inc;           /* zeroed once, reused every cycle   */
memset(&inc, 0, sizeof(inc));
inc.ctrl_grp                        = 0x01;           /* R1              */
inc.grp_pos_info[0].pos_tag.data[0] = 0x3F;           /* X..Rz           */
inc.grp_pos_info[0].pos_tag.data[3] = MP_INC_BF_DTYPE;/* base frame      */

FOREVER {
    mpClkAnnounce(MP_INTERPOLATION_CLK);
    for (ax = 0; ax < 6; ax++) inc.grp_pos_info[0].pos[ax] = step[ax];
    if (mpExRcsIncrementMove(&inc) != 0) {
        for (ax = 0; ax < 6; ax++) acc[ax] -= step[ax];   /* not applied */
    }
}
```
JOB side: the robot reaches the start pose, the JOB signals "start" (D var or SKILLSND), then waits:
`WAIT IN#(n)=ON T=10.00` (the timeout bounds the session). See inform-jobs.md.

## Path correction

`int mpMeiPutCorrPath(int sl_id, MP_POS_DATA *src_p);` with `sl_id = MP_SL_ID1` (or `MP_SL_ID2`), from the IP-clock task.

- It adds an offset to the **taught path of the move instruction that is running** (`MOVL`, etc.). The offsets **accumulate**
  during the move. It does nothing while the JOB isn't executing a move (on a `WAIT` the data is simply not used).
- **The shift outlives the move.** The controller keeps the accumulated shift for the rest of the SKILLSND session and
  adds it to the following moves (observed on a YRC1000micro). An app that resets its own accumulator at each new
  target while the JOB moves again drifts further every time. Track the total you have sent since the session started.
- **A return value of 0 is not proof that the step was applied.** Without a SKILLSND session the call returns
  `E_MP_INACT_SKILLCMD (-14)`, but inside a session a step sent while no move runs is not used, and nothing tells the
  app. Don't count such steps as applied.
- It uses the sensor ("SKILL") channel. The JOB starts the mode with `SKILLSND "..."`, and the app's receive task gets the
  command through `mpReceiveSkillCommand(MP_SL_ID1, &msg)` and releases the JOB with `mpEndSkillCommandProcess`. If the
  controller has not assigned the robot to the MotoPlus sensor API, `SKILLSND` raises **alarm 4475** and your receive call
  returns −1. That is a controller setting, not a code bug: see inform-jobs.md ("SKILLSND prerequisites").
- **Force-quit:** when the JOB is stopped and then the cursor is moved, the robot is jogged, a JOB is selected or the step
  is changed, the app receives `MP_SKILL_END` at the next start. Stop correcting; the interrupted move cannot resume
  corrected. The JOB has to send the start command again.
- Related calls: `mpMeiPutSpdOverride` (speed ratio 0–150 % in units of 0.01 %), `mpMeiPutForcePathEnd` (prefer an `UNTIL` clause in the JOB).
- Sample: SDK `SensorCtrl` (C + JOBs). That sample uses the robot frame (`MP_CORR_RF_DTYPE`); switch to BF/UF to match your data,
  and replace its bare global command variable with a proper hand-off.

## Refused steps: undo them, but keep the speed

A refused call means the robot did not move, so subtract that cycle's step from the accumulator. But don't zero the
"last step" (the speed state) right away. A JOB that loops over several `WAIT`s refuses a few cycles at every
instruction change; restarting from standstill through the acceleration limit each time makes the robot visibly stop and
start (seen on a testbed: about 0.3 s per gap).

```c
rc = mpExRcsIncrementMove(&inc);
if (rc != 0) {
    rejUs += cycleUs;
    for (ax = 0; ax < 6; ax++) {
        acc[ax] -= step[ax];                          /* not applied            */
        if (rejUs > 100000UL) last[ax] = 0;           /* really standing: reset */
    }
} else {
    rejUs = 0;
}
```
Up to about 100 ms the speed is kept and the missed distance is caught up within the speed limit. A longer refusal
(a `MOVL`, a HOLD) means the robot really stands, so restart from zero. The template `mpMain.c` implements this.

## Absolute moves, accumulated correction, and using both APIs

- **An absolute move discards increment moves.** After `mpExRcsIncrementMove` has shifted the robot, a `MOVL P…` goes to
  the taught or stored point, not to "point + shift". The app's accumulator must restart with it (re-anchor), or the JOB
  must not make absolute moves during a session. Symptom of getting this wrong: the robot jumps back at each new target.
- **Path correction shifts persist** (above). Symptom of ignoring it: the offset grows at each new target.
- **Both in one session** (increment move while the JOB waits, path correction while it moves) is possible in
  principle: offer the step to `mpExRcsIncrementMove`, and when it is refused because a move runs, send the same step
  with `mpMeiPutCorrPath`. Keep two totals (path steps accepted since the session started, and the overall accumulator),
  set the accumulator to the path total when a move starts, and offer path correction only when a move is likely running
  (not in the short gap between two `WAIT`s, where it would be counted but never applied). Treat this as experimental:
  it was designed from bench observations and is not proven on a robot. A JOB pause during a move can make the app
  count path steps the controller never applied.
- Choose with this in mind: following a part with the robot otherwise still needs only increment moves. Making the
  JOB's own moves end on a moving part (approach, lift) needs path correction, or offsets inside the app
  (tracking.md).

## Buffered targets

When **no JOB is running** and the app is the motion source (PLAY mode, servo on):
```c
mpMotSetCoord(grpNo, MP_BASE_TYPE, 0);
mpMotSetSpeed(grpNo, &spd);               /* MP_SPEED {vj, v, vr}       */
mpMotSetOrigin(grpNo, MP_ABSO_VAL);       /* or MP_INC_VAL              */
mpMotStart(0);
t.id = n; t.intp = MP_MOVL_TYPE; t.dst.coord = target;   /* MP_TARGET */
mpMotTargetSend(ctrlGrp, &t, timeoutTicks);
mpMotTargetReceive(grpNo, n, &recvId, timeoutTicks, 0);  /* arrival */
```
Check for free space with `mpMotTargetGetVacantBufNum`, and stop with `mpMotStop(0)` + `mpMotTargetClear(ctrlGrp, 0)`. Call these from NORMAL tasks.

## One-shot moves

`mpMOVL`, `mpMOVJ`, `mpIMOV`, `mpPulseMOVJ`, `mpPulseMOVL` take `*_SEND_DATA` and `MP_STD_RSP_DATA`. They **block**, only one motion
can run at a time, and they are for NORMAL tasks only. Use them for approach, retract or home moves, never as a servo loop.

## A bounded control law that works

All in integers, per axis, every cycle (keep it in a dependency-free header so it can be host-tested):
```
error = target - acc                      /* acc = correction applied so far */
if |error| <= deadzone:  step = 0
else:                    step = clamp(error * gain_pct / 100, ±max_step)
step = clamp(step, last_step ± max_accel) /* no jump from standstill */
acc += step
```
Send only the axes you mean to move (axis bitmask): correcting rotations from noisy data turns the tool for no reason.

Improvements for moving targets (conveyor, tracking; the full playbook is in tracking.md):
- **Feed-forward** the target's own per-cycle velocity (`target - prev_target`), so there is no steady lag at constant speed.
- **Braking limit:** cap the speed so it can still stop within the remaining error: `v(v+a)/2a ≤ |e|`. This prevents overshoot.
- **Envelope:** if `|acc|` or `|target|` goes past `MAX_CORR`, stop and raise a fault (never just clamp quietly).
- Watch 32-bit overflow on `velocity × time`. Split the multiply instead of using `long long` division, which is not linked.
- The integer floor stops low gains short of the target. Add a ±1 creep when `error ≠ 0` and `step == 0`.

## Stop ramp and fault behaviour

Never drop from full speed to zero in one cycle. On stop or fault, decay the last step (e.g. `step = step * 3 / 4`,
reaching 0 in about 10 cycles), then emit nothing. Raise the alarm from the NORMAL task, never from the cycle task.

## Reading the robot's position

From a NORMAL task:
```c
MP_CTRL_GRP_SEND_DATA s; MP_CART_POS_RSP_DATA r;
s.sCtrlGrp = 0;                          /* group index: 0 = R1          */
mpGetCartPos(&s, &r);                    /* r.lPos[0..5] µm / 0.0001°    */
```
`mpGetCartPosEx` adds a frame and tool choice. `mpGetPulsePos` gives commanded pulses and `mpGetFBPulsePos` gives feedback pulses.
`mpConvAxesToCartPos` / `mpConvCartPosToAxes` do forward and inverse kinematics (use IK to check reachability before you commit a target).
