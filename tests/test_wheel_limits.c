#include "ball_pit_wheel_limits.h"

#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// Numerical oracle uses SI units and the actual generated FOC input conversion.
static const double metres_per_rpm = 3.141592653589793 * 0.254 / 60.0;
static const double dt = WHEEL_TICK_MS / 1000.0;
static int foc(int command, int nmax) { return ((nmax * 32 / 125) * command * 16) >> 12; }

typedef struct {
  WheelLimits l;
  uint32_t now;
  double prev[2], rate[2];
  int scale[2];
} Rig;

static Rig rig(int left, int right) {
  Rig m = {.now = UINT32_MAX - 100, .scale = {left, right}};
  assert(wheel_limits_init(&m.l, left, right));
  wheel_limits_update(&m.l, m.now, true, 0, 0, false);
  return m;
}

static void tick(Rig *m, int steer, int speed, bool hard) {
  bool urgent = hard || m->l.ramp.hard_stop;
  m->now += WHEEL_TICK_MS;
  wheel_limits_update(&m->l, m->now, true, steer, speed, hard);
  double left = m->l.output_rpm_x16[0] / 16.0, right = m->l.output_rpm_x16[1] / 16.0;
  assert(fabs(left - right) * 3.0 * 254 / BALL_PIT_TRACK_MM <= 3.8);
  for (int w = 0; w < 2; ++w) {
    double rpm = m->l.ramp.sum[w] / (BRAKE_SAMPLES * 16000.0);
    int rpm_x16 = m->l.output_rpm_x16[w];
    double kmh = rpm_x16 / 16.0 * metres_per_rpm * 3.6;
    assert(kmh >= -0.5 && kmh <= 2.5);
    int polarity = w ? -1 : 1;
    int command = wheel_motor_command(rpm_x16 * polarity, m->l.gain[w]);
    assert(abs(command) <= 1000 && foc(command, m->scale[w]) == polarity * rpm_x16);
    assert(fabs(rpm_x16 / 16.0 - rpm) < 1 / 16.0 && (rpm_x16 || !command));
    assert(fabs(rpm) - fabs(m->prev[w]) <= 5 * dt + 1e-8);
    double rate = (rpm - m->prev[w]) * metres_per_rpm / dt;
    assert(fabs(rate) <= (urgent ? 0.60 : 0.40) + 1e-8);
    assert(fabs(rate - m->rate[w]) / dt <= (urgent ? 0.75 : 0.50) + 1e-8);
    m->prev[w] = rpm;
    m->rate[w] = rate;
  }
}

static void hold(Rig *m, int steer, int speed, int duration_ms) {
  for (int ms = 0; ms < duration_ms; ms += WHEEL_TICK_MS) tick(m, steer, speed, false);
}

static void limits_and_transitions(void) {
  Rig m = rig(835, 835);
  hold(&m, 0, INT16_MAX, 13000);
  assert(m.l.output_rpm_x16[0] == m.l.output_rpm_x16[1] && m.l.output_rpm_x16[0] >= 52*16);
  hold(&m, 0, INT16_MIN, 9000);
  assert(m.l.output_rpm_x16[0] == m.l.output_rpm_x16[1] && m.l.output_rpm_x16[0] == -167);
  hold(&m, 0, -250, 4000);  // Half of the existing remote's reverse range.
  assert(m.l.output_rpm_x16[0] == -83 && m.l.output_rpm_x16[1] == -83);
  hold(&m, 0, -500, 4000);
  assert(m.l.output_rpm_x16[0] == -167 && m.l.output_rpm_x16[1] == -167);
  hold(&m, 1000, 0, 4500);
  assert(m.l.output_rpm_x16[0] == -m.l.output_rpm_x16[1] && m.l.output_rpm_x16[0] == m.l.pivot_rpm_x16);
  assert(m.l.pivot_rpm_x16 == (int)(16 * 3.8 * BALL_PIT_TRACK_MM / (6 * 254)));
  hold(&m, -1000, 0, 4500);
  assert(m.l.output_rpm_x16[0] == -m.l.pivot_rpm_x16 && m.l.output_rpm_x16[1] == m.l.pivot_rpm_x16);
  hold(&m, 1000, 1000, 15000);
  assert(m.l.output_rpm_x16[0] == m.l.forward_rpm_x16 && m.l.output_rpm_x16[1] < m.l.output_rpm_x16[0]);
  hold(&m, -1000, -1000, 12500);
  assert(m.l.output_rpm_x16[0] == -m.l.reverse_rpm_x16);
  hold(&m, 0, 0, 4000);
  assert(!m.l.output_rpm_x16[0] && !m.l.output_rpm_x16[1]);

  m = rig(160, 80);  // Smaller, unequal native controller scales.
  hold(&m, 0, 1000, 4000);
  assert(m.l.output_rpm_x16[0] == m.l.output_rpm_x16[1] && m.l.output_rpm_x16[0] <= 80);
  assert(m.l.output_rpm_x16[0] > 64);
}

static void stopping_profile(bool hard) {
  Rig m = rig(835, 835);
  hold(&m, 0, 1000, 13000);
  double previous = m.l.output_rpm_x16[0] * metres_per_rpm / 16;
  double distance = 0, peak = 0, elapsed = 0;
  for (int ms = 0; ms < 4500; ms += WHEEL_TICK_MS) {
    // Even an immediate subsequent live drive request cannot downgrade an urgent stop in flight.
    tick(&m, 0, hard && ms ? 1000 : 0, hard && ms == 0);
    double current = m.l.output_rpm_x16[0] * metres_per_rpm / 16;
    assert(current <= previous && current >= 0);
    distance += dt * previous;  // The motor target holds until the next update.
    elapsed += dt;
    peak = fmax(peak, -m.rate[0]);
    previous = current;
    if (!m.l.ramp.sum[0]) break;
  }
  assert(!m.l.ramp.sum[0] && !m.l.ramp.sum[1]);
  assert(fabs(peak - (hard ? 0.60 : 0.40)) < 0.002);
  assert(fabs(distance - (hard ? 0.68 : 0.88)) < 0.025);
  assert(fabs(elapsed - (hard ? 1.96 : 2.54)) < 0.06);
  printf("%s stop at full forward command: %.3f m, %.3f s, peak %.3f m/s²\n",
         hard ? "Hard" : "Normal", distance, elapsed, peak);
}

static void sustained_acceleration(int speed) {
  Rig m = rig(835, 835);
  hold(&m, 0, speed, 1000);  // Past the initial 0.8 s rise, with room below either speed ceiling.
  int start = m.l.output_rpm_x16[0];
  int previous = start, last_change_ms = -1;
  const int direction = speed > 0 ? 1 : -1;
  for (int ms = WHEEL_TICK_MS; ms <= 1000; ms += WHEEL_TICK_MS) {
    tick(&m, 0, speed, false);
    int current = m.l.output_rpm_x16[0];
    assert(current == m.l.output_rpm_x16[1]);
    if (current == previous) continue;
    assert(current == previous + direction);
    if (last_change_ms >= 0) {
      int gap_ms = ms - last_change_ms;
      assert(gap_ms == 10 || gap_ms == 15);
    }
    last_change_ms = ms;
    previous = current;
  }
  assert(previous - start == direction * 5 * 16);
}

static void timing_and_faults(void) {
  Rig m = rig(835, 835);
  hold(&m, 0, 1000, 2000);
  WheelLimits on_time = m.l;
  // Duplicate updates and a delayed control loop cannot earn extra command movement.
  wheel_limits_update(&m.l, m.now + 4, true, 0, 1000, false);
  assert(m.l.ramp.head == on_time.ramp.head);
  wheel_limits_update(&m.l, m.now + 60000, true, 0, 1000, false);
  wheel_limits_update(&on_time, m.now + 5, true, 0, 1000, false);
  assert(on_time.last_step_ms == m.now + 5);
  assert(m.l.ramp.sum[0] == on_time.ramp.sum[0]);
  // Disable while braking bypasses both profiles. No filtered history on restart.
  wheel_limits_update(&m.l, m.now + 60005, true, 0, 0, true);
  wheel_limits_update(&m.l, m.now + 60006, false, 0, 1000, true);
  assert(!m.l.driving && !m.l.output_rpm_x16[0] && !m.l.output_rpm_x16[1] && !m.l.ramp.sum[0]);
  wheel_limits_update(&m.l, m.now + 90000, true, 0, 1000, false);
  assert(!m.l.output_rpm_x16[0] && !m.l.ramp.hard_stop);
  for (int i = 0; i < 2; ++i) {
    WheelLimits bad;
    assert(!wheel_limits_init(&bad, i ? 836 : 3, 835));
    wheel_limits_update(&bad, 0, true, 1000, 1000, false);
    assert(!bad.driving && !bad.output_rpm_x16[0]);
  }
}

static void changing_targets(void) {
  Rig m = rig(835, 835);
  unsigned random = 341;
  // Overlapping and repeated commands, acceleration into braking, signed changes and near-zero targets.
  for (int n = 0; n < 2500; ++n) {
    random = random * 1664525u + 1013904223u;
    int speed = (int)(random % 2001) - 1000;
    int steer = (int)(random >> 16) % 2001 - 1000;
    unsigned duration_ms = 25 * (1 + (random >> 24) % 70);
    for (unsigned ms = 0; ms < duration_ms; ms += WHEEL_TICK_MS)
      tick(&m, steer, speed, n % 23 == 0 && ms < 200);
  }
  hold(&m, 0, 1000, 16250);
  hold(&m, 0, 0, 400);
  for (int ms = 0; ms < 3000; ms += WHEEL_TICK_MS) tick(&m, 0, 0, true); // escalate midway without restarting the ramp
  assert(!m.l.output_rpm_x16[0] && !m.l.output_rpm_x16[1]);
}

int main(void) {
  sustained_acceleration(1000);
  sustained_acceleration(-500);
  limits_and_transitions();
  stopping_profile(false);
  stopping_profile(true);
  timing_and_faults();
  changing_targets();
  puts("Forward, reverse, yaw, acceleration, jerk, UART-stop latch and reset checks passed.");
  return 0;
}
