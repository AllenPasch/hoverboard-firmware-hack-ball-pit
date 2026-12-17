// Offline inputs to the Pi lookup. Build this with the same profile and
// limiter as the board. No simulation or trajectory integration on the Pi.
#include "ball_pit_wheel_limits.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

// Units: 1/16 RPM held for one tick, and ticks until fully settled.
static void replay(WheelLimits initial, unsigned strength, int *sum, int *duration) {
  int travel = 0, ticks = 0;
  while (!wheel_complete(&initial)) {
    assert(ticks < 1200);
    travel += abs(initial.output_rpm_x16[0]);
    wheel_limits_update(&initial, true, 0, 0, strength);
    ++ticks;
  }
  if (travel > *sum)
    *sum = travel;
  if (ticks > *duration)
    *duration = ticks;
}

int main(void) {
  WheelLimits base;
  if (!wheel_limits_init(&base, BALL_PIT_FORWARD_RPM_X16, BALL_PIT_FORWARD_RPM_X16))
    return 1;
  printf("2 %u %u %u %u %u\n", pit_profile(BALL_PIT_TRACK_MM), BALL_PIT_TRACK_MM, BALL_PIT_TYRE_MM,
         WHEEL_TICK_MS, PIT_MAX);
  // Index by upper attainable speed, including in-flight demand and any
  // residual increase. Start with the maximum approach slope that can still
  // unwind at or below that bound, and compare steady and already slowing.
  for (int count = 0; count <= 960; ++count) {
    WheelLimits steady = base, rising = base;
    for (int w = 0; w < 2; w++) {
      steady.output_rpm_x16[w] = count;
      steady.ramp.lead[w] = count * PIT_SCALE;
    }
    rising = steady;
    // Invert the positive jerk tail to find the largest rising state
    // whose peak fits this speed bound. Include very slow starts as well.
    const int jerk = wheel_brake_step(PIT_B90) / PIT_RISE_TICKS;
    int lo = 0, hi = PIT_ACCEL_STEP;
    while (lo < hi) {
      int slope = (lo + hi + 1) / 2;
      int n = slope / jerk;
      int tail = n * slope - jerk * n * (n + 1) / 2;
      if (tail + (slope + 1) / 2 <= count * PIT_SCALE)
        lo = slope;
      else
        hi = slope - 1;
    }
    int n = lo / jerk;
    int tail = n * lo - jerk * n * (n + 1) / 2;
    for (int w = 0; w < 2; w++) {
      rising.ramp.step[w] = lo;
      rising.ramp.lead[w] -= tail;
      rising.output_rpm_x16[w] = (2 * rising.ramp.lead[w] - lo) / (2 * PIT_SCALE);
    }
    WheelLimits falling = steady;
    for (int t = 0; t < 10; t++)
      wheel_limits_update(&falling, true, 0, 0, 0);
    for (unsigned b = PIT_B90; b <= PIT_MAX; ++b) {
      int travel = 0, ticks = 0;
      replay(steady, b, &travel, &ticks);
      replay(falling, b, &travel, &ticks);
      int decreasing = travel;
      replay(rising, b, &travel, &ticks);
      printf("%d %u %d %d %d\n", count, b, travel, ticks, decreasing);
    }
  }
  return ferror(stdout);
}
