# Tracking a moving part from slow, delayed measurements

Field notes from a vision-guided conveyor-tracking app (6-DoF pose from a 3D camera about once per second, about
1.5 s old on arrival, part moving at constant speed, YRC1000micro). The same structure fits seam tracking or any
"follow something from occasional snapshots" job. Items marked *(observed)* were seen on that one controller: confirm
them on yours.

## Contents
- The model: predict, then follow
- New-result detection
- Reference pose: fold in or re-anchor
- Keeping the robot moving between and during measurements
- Moving relative to the part while following it
- Session limits and faults
- Tuning order (and how to tell the errors apart)
- An "in position" flag for the JOB or PLC
- Testing without the sensor

## The model: predict, then follow

A camera result is a **snapshot of the past**. Aiming at it means aiming where the part was.

```
capture time = arrival time - latency          (or an exact trigger timestamp if you have one)
predicted    = pose at capture + velocity * (now - capture time)
target       = predicted - reference           (the correction the robot must carry)
```
The corrector evaluates this every interpolation cycle and applies the bounded law from motion-control.md with
**feed-forward**, so a constant-speed part is followed with zero steady lag.

- **One time base.** Let the corrector advance a millisecond counter by the measured cycle each wake-up, and stamp
  everything with it. Subtract with unsigned arithmetic so the wrap is harmless.
- **Velocity source**, in order of robustness: a conveyor encoder read with `mpGetCounterPulse` (sample it in a NORMAL
  task into a short history and interpolate the count at capture time; it is missing from the Sim library, so stub it);
  a known constant speed in a parameter (open loop: a 2 % speed error is 10 mm after 4 s at 125 mm/s); an estimate
  from successive captures of the same part (alpha-beta filter with outlier gating; needs at least two captures).
- **Catch-up.** When the result arrives the part is already `speed x latency` downstream, plus the JOB's approach time.
  The speed limit must be well above the part speed: catch-up speed = limit - part speed.
- **Overflow.** `velocity x elapsed` overflows 32 bits quickly in um and ms. Split the multiply (see `mpcMulDiv` in the
  template); 64-bit division does not link.
- **Structured-light 3D cameras** expose for 0.3 to 1 s. A part that moves during the exposure can distort the point
  cloud. Ask the vendor whether moving capture is validated, and ramp the conveyor speed up from low.

## New-result detection

- Best: the writer increments a sequence counter after the payload (communication.md).
- With a vendor JOB that only fills a P variable, treat **a changed, non-zero pose** as a new result. Have the JOB clear
  the P variable before each capture (`SUB P071 P071`), so a capture that returns exactly the same pose still counts.
- The first read after boot is a **baseline**, not a result. A result serves **one** session: remember which one the last
  session consumed, or a restart tracks a stale pose.
- A result that arrived shortly before the start command is valid (the app watches the variable all the time). Accept it
  if it is younger than the prediction horizon, otherwise wait a bounded time for a new one and fault.

## Reference pose: fold in or re-anchor

The app counts the correction it has applied since the session started. An **absolute move in the JOB (`MOVL P071`)
physically discards the increment moves made before it** *(observed)*, while the app still counts them. So a second
measurement during a session needs an explicit policy, selectable by a parameter:

| Policy | What a new measurement does | Use when |
|---|---|---|
| **Fold in** | refines the predicted pose; the reference stays the first capture; no jump | the JOB makes no absolute move after the first approach (the robot just keeps following) |
| **Re-anchor** | new reference, applied correction back to 0 | the JOB moves to each new pose before following again |

Mixing them up shows as: *the robot jumps back upstream at every capture* (absolute move with fold-in), or as a growing
downstream offset (re-anchor without the move). With fold-in, one approach move is enough: moving to each new captured
pose means moving to where the part was `latency` ago.

## Keeping the robot moving between and during measurements

With increment moves the robot is corrected only while the JOB that owns the robot is on a `WAIT` (motion-control.md).
Ways to keep that true while other work happens:

- **Let the slow work happen inside WAITs.** Vendor JOBs that hand work to a background app typically end on
  `WAIT <busy flag>=0`. That `WAIT`, inside a `CALL`ed JOB, counts *(observed)*: the robot kept following during the
  whole capture. Design your own handshakes the same way (inform-jobs.md, mailbox pattern).
- **Bridge the gaps.** The few `SET` / `CALL` / `JUMP` lines between two `WAIT`s refuse a handful of cycles. Keep the
  speed over a short refusal instead of restarting from standstill (motion-control.md, "Refused steps"); otherwise the
  robot visibly stops and starts.
- **A concurrent JOB cannot take over the robot work.** A JOB without a control group cannot `CALL` JOBs that have
  one (alarm 4474) and cannot execute `SKILLSND` (alarm 4475 / 4524). Keep everything that needs the robot in the
  master JOB; a sub task started with `PSTART` can only do variable and I/O logic.

## Moving relative to the part while following it

Approach, grasp, lift: the robot must add its own motion to the following motion.

1. **Offsets in the app (simplest).** Add offset parameters (e.g. three D variables, um) that the app adds to its target
   and ramps with the same speed and acceleration limits. The JOB stays on `WAIT`s and changes the offset with instant
   instructions:
   ```
   WAIT IN#(1)=ON T=5.00        ' follow the part
   SET D085 100000              ' +100 mm in Z, ramped by the app while following
   WAIT IN#(2)=ON T=3.00
   DOUT OT#(1) ON               ' gripper: instant
   WAIT IN#(3)=ON T=1.00        ' "gripper closed" input: still following
   ```
   Count the offset in the envelope.
2. **Path correction.** The JOB's own `MOVL`s end on the moving part because the controller shifts them. Needs a
   SKILLSND session. Remember that the shift persists for the rest of the session (motion-control.md).
3. A JOB sitting on a `WAIT` cannot execute `DOUT`. Trigger the gripper between two `WAIT`s (as above), from the app
   with `mpWriteIO`, or with path correction keep a slow tracked move running (`MOVL ... NWAIT`, then `DOUT`).

## Session limits and faults

- **Prediction horizon:** stop when the tracked capture is older than N ms. Never extrapolate forever.
- **Wait-for-result timeout** after the start command.
- **Envelope** on the total correction. It also bounds the session: `envelope / part speed` seconds of following. A
  production JOB must end the session and return before that; the robot's reach is a limit anyway.
- Make `envelope > speed x horizon`, so the meaningful fault (capture too old) fires first. Otherwise the two faults
  alternate after a stop; raise only the first fault of a session (safety-and-robustness.md).
- **Correct only the axes that move.** On a conveyor that only translates, mask the rotations: small orientation
  differences between captures (noise, or a symmetric part whose match flips) otherwise rotate the tool for no reason
  *(observed)*.

## Tuning order (and how to tell the errors apart)

Tune in this order; each step assumes the previous ones are right.

1. **Cycle time:** read the measured value from telemetry. A wrong assumption scales every speed.
2. **Direction:** the robot must move with the part. If not, flip the sign of the speed or fix the axis.
3. **Static accuracy first:** part stationary, robot at the measured pose. An offset here is calibration or tool
   definition (a pose stored with tool 0 is the flange). Constant at every position = tool/TCP; position-dependent =
   hand-eye calibration. **Do not hide it with the latency parameter**: latency error scales with speed, this does not.
4. **Speed:** a gap that **grows** with time = wrong speed value. Time the conveyor with a stopwatch.
5. **Latency:** a **constant** gap at speed = wrong latency: correct by `gap / speed`.
6. **Catch-up feel:** too slow = raise the speed limit; too abrupt = lower the acceleration limit.
7. Then raise the conveyor speed in steps, re-checking measurement quality.

Integer resolution: a per-cycle acceleration of 1 unit at a 2 ms cycle is four times the acceleration of 1 unit at
4 ms. If parameters are defined per 4 ms and converted, small values round up badly. Keep sub-unit resolution (fixed
point) in the control math if the start feels abrupt on short cycles.

## An "in position" flag for the JOB or PLC

Publish one variable that turns 1 when the session is running and the largest error of the enabled linear axes has
stayed within a tolerance for a hold time, and back to 0 on any excursion, stop or fault. Write it **immediately** when
it changes, not on the telemetry period. The JOB can gate the gripper on it. It compares the robot with the *predicted*
position, so a calibration offset does not show in it.

## Testing without the sensor

- **Built-in generator:** a mode where the target comes from a synthetic pattern (step, ramp, triangle) exercises the
  whole loop with no vision connected.
- **Fake captures:** with change-detection, typing a pose into the P variable on the pendant is a new result.
- **Host tests:** keep the predictor and the control law in dependency-free headers and simulate "part at constant
  speed, captured once with latency and noise" on a PC. This found the lag, overshoot and overflow bugs before the
  robot did.
- **A read-only PC monitor** over the controller's Ethernet server (communication.md) to plot target, applied and error
  while the robot moves; you cannot read a pendant variable screen fast enough.
