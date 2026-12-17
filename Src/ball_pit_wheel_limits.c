#include "ball_pit_wheel_limits.h"

#include <stdlib.h>
#include <string.h>

enum { FULL = 1000, REMOTE_REVERSE = 500 };
_Static_assert(BALL_PIT_TRACK_MM > 0 && BALL_PIT_TRACK_MM <= 65535, "invalid drive track");

static int min_int(int a, int b) { return a < b ? a : b; }
static int clamp(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }

bool wheel_limits_init(WheelLimits *l, int16_t left_scale_rpm_x16, int16_t right_scale_rpm_x16) {
  *l = (WheelLimits){0};
  if (left_scale_rpm_x16 <= 0 || left_scale_rpm_x16 > BALL_PIT_FORWARD_RPM_X16 ||
      right_scale_rpm_x16 <= 0 || right_scale_rpm_x16 > BALL_PIT_FORWARD_RPM_X16) return false;
  l->gain[0] = left_scale_rpm_x16 * 32 / 125;
  l->gain[1] = right_scale_rpm_x16 * 32 / 125;
  // Every speed count through this symmetric ceiling is encodable on both motors.
  int gain = min_int(l->gain[0], l->gain[1]);
  l->forward_rpm_x16 = FULL * gain / 256;
  l->reverse_rpm_x16 = min_int(l->forward_rpm_x16, (int)(BALL_PIT_REVERSE_KMH * 16 / (3.6 * WHEEL_MPS_PER_RPM)));
  // Half of the differential wheel RPM = yaw (deg/s) × track / (6 × tyre diameter).
  l->pivot_rpm_x16 = min_int(l->reverse_rpm_x16, (int)(16 * BALL_PIT_TURN_DEG_S * BALL_PIT_TRACK_MM / (6 * BALL_PIT_TYRE_MM)));
  return l->forward_rpm_x16 > 0;
}

int16_t wheel_motor_command(int target_rpm_x16, unsigned gain) {
  if (!target_rpm_x16 || !gain) return 0;
  // ceil(target × 256 / gain) inverts the controller's signed arithmetic right shift.
  return (target_rpm_x16 * 256 + (target_rpm_x16 > 0 ? (int)gain - 1 : 0)) / (int)gain;
}

static void mix_targets(WheelLimits *l, int steer, int speed) {
  int yaw = clamp(steer, -FULL, FULL) * l->pivot_rpm_x16 / FULL;
  // The existing ESP32 sends -500 at full reverse. Preserve proportional throttle below it.
  int straight = speed < 0 ? clamp(speed, -REMOTE_REVERSE, 0) * l->reverse_rpm_x16 / REMOTE_REVERSE
                           : clamp(speed, 0, FULL) * l->forward_rpm_x16 / FULL;
  straight = clamp(straight, -l->reverse_rpm_x16 + abs(yaw), l->forward_rpm_x16 - abs(yaw));
  l->request_rpm_x16[0] = straight + yaw;
  l->request_rpm_x16[1] = straight - yaw;
}

bool wheel_complete(const WheelLimits *l) {
  return !l->ramp.lead[0] && !l->ramp.lead[1] && !l->ramp.step[0] && !l->ramp.step[1] &&
         !l->output_rpm_x16[0] && !l->output_rpm_x16[1];
}

// Extra velocity before this acceleration can return to zero at maximum jerk.
static int taper(int step, int jerk) {
  int n = abs(step) / jerk;
  int tail = n * abs(step) - jerk * n * (n + 1) / 2;
  return step < 0 ? -tail : tail;
}

// Largest next step that can taper to zero by the target. Invert the
// triangular sum in taper(), using integers to finish exactly at rest.
static int reachable(int gap, int limit, int jerk) {
  if (gap >= limit + taper(limit, jerk)) return limit;
  int n = 0;
  while (gap >= (n + 1) * jerk) gap -= ++n * jerk;
  return n * jerk + gap / (n + 1);
}

void wheel_limits_update(WheelLimits *l, bool drive, int16_t steer, int16_t speed, unsigned stop) {
  WheelRamp *r = &l->ramp;
  l->driving = drive && l->forward_rpm_x16;
  if (!l->driving) {
    *r = (WheelRamp){0};
    l->request_rpm_x16[0] = l->request_rpm_x16[1] = l->output_rpm_x16[0] = l->output_rpm_x16[1] = 0;
    return;
  }
  if (stop > r->committed) r->committed = stop;
  mix_targets(l, steer, speed);
  for (int w = 0; w < 2; ++w)
    if ((int64_t)l->request_rpm_x16[w] * (2*r->lead[w]-r->step[w]) < 0) r->reversing = true;
  if (r->committed || r->reversing) l->request_rpm_x16[0] = l->request_rpm_x16[1] = 0;

  const int accel = PIT_ACCEL_STEP;
  const int brake = wheel_brake_step(r->committed);
  const int jerk = brake / PIT_RISE_TICKS;
  int next[2], unwind[2], end[2];
  for (int w = 0; w < 2; ++w) {
    int delta = l->request_rpm_x16[w] * PIT_SCALE - r->lead[w];
    int limit = (int64_t)delta * r->lead[w] < 0 ? brake : accel;
    int wanted = reachable(abs(delta), limit, jerk);
    int lo = r->step[w] - jerk, hi = r->step[w] + jerk;
    next[w] = clamp(delta < 0 ? -wanted : wanted, lo, hi);
    unwind[w] = clamp(0, lo, hi);
    end[w] = r->lead[w] + next[w] + taper(next[w], jerk);
  }
  // With mixed direct input, reserve room for BOTH slopes to unwind.
  // The difference is monotone during that unwind, including when one ends first.
  if (abs(end[0] - end[1]) > 2 * l->pivot_rpm_x16 * PIT_SCALE) {
    next[0] = unwind[0];
    next[1] = unwind[1];
  }
  for (int w = 0; w < 2; ++w) {
    r->step[w] = next[w];
    r->lead[w] += next[w];
    // Trapezoidal integration. Truncate only the target sent to the FOC.
    l->output_rpm_x16[w] = (2*r->lead[w]-next[w]) / (2 * PIT_SCALE);
  }
  if (wheel_complete(l)) *r = (WheelRamp){0};
}
