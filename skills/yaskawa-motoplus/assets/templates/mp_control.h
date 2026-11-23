/******************************************************************************
 * mp_control.h  -  Pure integer control math for a MotoPlus corrector task.
 *
 * NO MotoPlus dependency: this header compiles with any C compiler, so the
 * logic can be unit-tested on a PC (see test/mp_control_test.c).
 * C89, integers only, no 64-bit division (libgcc is not linked on the
 * controller), safe to call from the interpolation-clock task.
 *
 * Units are whatever the caller uses consistently; for MotoPlus Cartesian
 * data that is 0.001 mm (linear) and 0.0001 deg (angular) per cycle.
 *****************************************************************************/
#ifndef MP_CONTROL_H
#define MP_CONTROL_H

/* Clamp v to [-lim, +lim]. lim < 0 is treated as 0. */
static long mpcClamp(long v, long lim)
{
    if (lim < 0) {
        lim = 0;
    }
    if (v > lim) {
        return lim;
    }
    if (v < -lim) {
        return -lim;
    }
    return v;
}

static long mpcAbs(long v)
{
    return (v < 0) ? -v : v;
}

/* (a * num) / den without 64-bit math. Splits a into quotient and remainder
 * of den. Requirements: den * num and the result must fit in 32 bits.     */
static long mpcMulDiv(long a, long num, long den)
{
    long q, r;

    if (den == 0) {
        return 0;
    }
    q = a / den;
    r = a % den;
    return q * num + (r * num) / den;
}

/* Largest speed v (per cycle) from which a deceleration of a per cycle still
 * stops within distance d:  v * (v + a) / (2a) <= d.                       */
static long mpcBrakeSpeed(long d, long a)
{
    long v = 0;

    if (a <= 0 || d <= 0) {
        return (d > 0) ? d : 0;
    }
    if (d > 100000000L) {                   /* keep v*v inside 32 bits      */
        d = 100000000L;
    }
    while ((v + 1) * (v + 1 + a) <= 2 * a * d) {
        v += 1 + v / 8;                     /* coarse-then-fine growth      */
    }
    while (v > 0 && v * (v + a) > 2 * a * d) {
        v--;
    }
    return v;
}

/* One bounded step toward target.
 *   target   desired total correction
 *   *acc     correction applied so far (updated)
 *   last     step emitted in the previous cycle
 *   gainPct  proportional gain in percent (100 = close the error at once)
 *   maxStep  per-cycle speed limit           (>= 0)
 *   deadzone no motion while |error| <= deadzone
 *   maxAcc   per-cycle change of step limit  (<= 0 disables accel/braking)
 * Returns the step to emit this cycle. With maxAcc > 0 the motion starts
 * gently, brakes before the target and does not overshoot.                 */
static long mpcStep(long target, long *acc, long last, long gainPct,
                    long maxStep, long deadzone, long maxAcc)
{
    long err  = target - *acc;
    long step = 0;
    long vb;

    if (mpcAbs(err) > deadzone) {
        step = mpcMulDiv(err, gainPct, 100L);
        if (step == 0) {                    /* integer floor would stall    */
            step = (err > 0) ? 1 : -1;
        }
        step = mpcClamp(step, maxStep);
    }
    if (maxAcc > 0) {
        vb = mpcBrakeSpeed(mpcAbs(err), maxAcc);
        if (vb < 1 && step != 0) {
            vb = 1;                         /* always able to creep in      */
        }
        step = mpcClamp(step, vb);          /* braking distance limit       */
        if (step > last + maxAcc) {         /* acceleration limit           */
            step = last + maxAcc;
        } else if (step < last - maxAcc) {
            step = last - maxAcc;
        }
        /* the acceleration limit must never carry us past the target       */
        if ((err >= 0 && step > err) || (err <= 0 && step < err)) {
            step = err;
        }
    }
    *acc += step;
    return step;
}

/* Stop ramp: decay the previous step to zero over a few cycles (~3/4 per
 * cycle) instead of stopping dead.                                         */
static long mpcRampDown(long last)
{
    long s = (last * 3) / 4;

    if (s == last) {                        /* |last| <= 3: finish          */
        s = 0;
    }
    return s;
}

/* Convert a speed in micrometres per second into micrometres per cycle for
 * a given cycle time in microseconds (rounded, at least 1 if speed > 0).  */
static long mpcPerCycle(long umPerSec, long cycleUs)
{
    /* two stages keep every intermediate product inside 32 bits           */
    long t = mpcMulDiv(umPerSec, cycleUs, 1000L);   /* nm per cycle        */
    long v = (t + ((t >= 0) ? 500L : -500L)) / 1000L;

    if (v == 0 && umPerSec > 0) {
        v = 1;
    }
    return v;
}

#endif /* MP_CONTROL_H */
