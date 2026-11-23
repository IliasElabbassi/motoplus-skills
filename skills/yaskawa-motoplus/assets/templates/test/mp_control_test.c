/* Host regression tests for mp_control.h. No robot, no SDK needed.
 *   MSVC : cl /nologo mp_control_test.c && mp_control_test.exe
 *   GCC  : gcc -std=c89 -Wall -o mp_control_test mp_control_test.c && ./mp_control_test
 * Exit code 0 = all checks passed.                                          */
#include <stdio.h>
#include "../mp_control.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond, msg) do { if (cond) { g_pass++; } else { g_fail++; \
    printf("FAIL: %s (line %d)\n", msg, __LINE__); } } while (0)

/* Run the step law until it settles; report overshoot, max |step| and
 * max |step change|.                                                        */
static long simulate(long target, long gain, long maxStep, long dz, long acc,
                     int cycles, long *maxS, long *maxJ, long *over)
{
    long a = 0, last = 0, s;
    int  i;

    *maxS = *maxJ = *over = 0;
    for (i = 0; i < cycles; i++) {
        s = mpcStep(target, &a, last, gain, maxStep, dz, acc);
        if (mpcAbs(s) > *maxS) *maxS = mpcAbs(s);
        if (mpcAbs(s - last) > *maxJ) *maxJ = mpcAbs(s - last);
        if (target >= 0 && a - target > *over) *over = a - target;
        if (target <  0 && target - a > *over) *over = target - a;
        last = s;
    }
    return a;
}

int main(void)
{
    long a, last, s, maxS, maxJ, over;
    int  i;

    /* clamp / abs / muldiv */
    CHECK(mpcClamp(50, 40) == 40, "clamp high");
    CHECK(mpcClamp(-50, 40) == -40, "clamp low");
    CHECK(mpcClamp(5, -1) == 0, "negative limit = 0");
    CHECK(mpcMulDiv(2000000000L, 3, 4) == 1500000000L, "muldiv no overflow");
    CHECK(mpcMulDiv(-7, 1, 2) == -3, "muldiv truncates toward zero");
    CHECK(mpcMulDiv(5, 1, 0) == 0, "muldiv div by zero");

    /* per-cycle conversion: 10 mm/s at 4 ms = 40 um, at 2 ms = 20 um */
    CHECK(mpcPerCycle(10000L, 4000L) == 40, "10 mm/s @4ms");
    CHECK(mpcPerCycle(10000L, 2000L) == 20, "10 mm/s @2ms");
    CHECK(mpcPerCycle(100L, 2000L) == 1, "tiny speed at least 1");
    CHECK(mpcPerCycle(500000L, 16000L) == 8000, "500 mm/s @16ms, no overflow");

    /* basic step without acceleration limit */
    a = 0;
    s = mpcStep(1000, &a, 0, 100, 40, 0, 0);
    CHECK(s == 40 && a == 40, "max step clamp");
    a = 990;
    s = mpcStep(1000, &a, 40, 100, 40, 0, 0);
    CHECK(s == 10 && a == 1000, "final partial step");
    a = 0;
    s = mpcStep(5, &a, 0, 100, 40, 10, 0);
    CHECK(s == 0 && a == 0, "dead-zone holds");
    a = 0;
    s = mpcStep(1, &a, 0, 10, 40, 0, 0);
    CHECK(s == 1, "low gain creeps instead of stalling");

    /* converges exactly, gain 50 % */
    a = simulate(10000, 50, 40, 0, 0, 2000, &maxS, &maxJ, &over);
    CHECK(a == 10000, "gain 50 converges exactly");
    CHECK(over == 0, "gain 50 no overshoot");

    /* acceleration + braking: smooth, bounded, no overshoot */
    a = simulate(50000, 100, 40, 0, 2, 5000, &maxS, &maxJ, &over);
    CHECK(a == 50000, "accel-limited converges");
    CHECK(maxS <= 40, "speed limit respected");
    CHECK(over == 0, "no overshoot with braking");
    CHECK(maxJ <= 2 + 1, "step change bounded (final creep allowed)");

    a = simulate(-30000, 100, 40, 0, 1, 5000, &maxS, &maxJ, &over);
    CHECK(a == -30000, "negative target converges");
    CHECK(over == 0, "negative target no overshoot");

    a = simulate(7, 100, 40, 0, 3, 100, &maxS, &maxJ, &over);
    CHECK(a == 7 && over == 0, "short move lands exactly");

    /* braking speed helper */
    CHECK(mpcBrakeSpeed(0, 2) == 0, "brake at target");
    CHECK(mpcBrakeSpeed(1000000000L, 1) > 0, "brake huge distance no overflow");
    s = mpcBrakeSpeed(1000, 2);
    CHECK(s * (s + 2) <= 2 * 2 * 1000 && (s + 1) * (s + 3) > 4000, "brake speed exact");

    /* ramp down reaches zero in a few cycles and never changes sign */
    last = 40;
    for (i = 0; i < 20 && last != 0; i++) {
        s = mpcRampDown(last);
        CHECK(s >= 0 && s < last, "ramp decreases");
        last = s;
    }
    CHECK(last == 0 && i <= 15, "ramp ends");
    CHECK(mpcRampDown(-40) < 0 && mpcRampDown(-40) > -40, "ramp negative");

    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
