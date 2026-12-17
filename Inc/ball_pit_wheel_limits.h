#ifndef BALL_PIT_WHEEL_LIMITS_H
#define BALL_PIT_WHEEL_LIMITS_H

#include <stdbool.h>
#include <stdint.h>

// Track is a lower bound on the centre-to-centre distance of the two driven tyres.
// The proposed outboard hubs straddle a 1 m deck. Override for a narrower layout.
#ifndef BALL_PIT_TRACK_MM
#define BALL_PIT_TRACK_MM 1000
#endif
#define BALL_PIT_TYRE_MM 254
#define BALL_PIT_FORWARD_KMH 2.5
#define BALL_PIT_REVERSE_KMH 0.5
#define BALL_PIT_TURN_DEG_S 3.8
#define BALL_PIT_ACCEL_RPM_S 5
#include "ball_pit_protocol.h"
#define BALL_PIT_NORMAL_DECEL PIT_B90_DECEL
#define BALL_PIT_HARD_DECEL 0.60
enum { WHEEL_TICK_MS = 5, PIT_SCALE = 1000000 };
#define WHEEL_MPS_PER_RPM (3.141592653589793 * BALL_PIT_TYRE_MM / 60000.0)
#define PIT_ACCEL_STEP (BALL_PIT_ACCEL_RPM_S * 16 * PIT_SCALE / (1000 / WHEEL_TICK_MS))
#define PIT_RISE_TICKS ((int)(PIT_RISE_S * 1000 / WHEEL_TICK_MS))
static inline int wheel_brake_step(unsigned strength) {
  return (int)(pit_deceleration(strength) * (16 * PIT_SCALE * (WHEEL_TICK_MS / 1000.) / WHEEL_MPS_PER_RPM));
}
// The rpm_x16 suffix means RPM multiplied by 16 (Q4 fixed point). One count is 1/16 RPM.
#define BALL_PIT_FORWARD_RPM_X16 ((int)(BALL_PIT_FORWARD_KMH * 16 / (3.6 * WHEEL_MPS_PER_RPM)))

// lead = velocity + half a step of acceleration. Units are millionths
// of one 1/16 RPM count. Acceleration is expressed per service step.
typedef struct {
  int32_t lead[2], step[2];
  unsigned committed;
  bool reversing;
} WheelRamp;

typedef struct {
  WheelRamp ramp;
  uint16_t gain[2];
  int16_t forward_rpm_x16, reverse_rpm_x16, pivot_rpm_x16;
  int16_t request_rpm_x16[2], output_rpm_x16[2];  // left, right; positive moves the vehicle forward
  bool driving;
} WheelLimits;

bool wheel_limits_init(WheelLimits *limits, int16_t left_scale_rpm_x16, int16_t right_scale_rpm_x16);
void wheel_limits_update(WheelLimits *limits, bool drive,
                         int16_t steer, int16_t speed, unsigned stop);
// Positive evidence only. A matching lower target must still be in force.
static inline bool wheel_slowing(const WheelLimits *l) {
  for (int w=0;w<2;++w)
    if (!l->driving || l->ramp.step[w]>=0 || l->request_rpm_x16[w]<0 ||
        l->request_rpm_x16[w]>=l->output_rpm_x16[w]) return false;
  return true;
}
bool wheel_complete(const WheelLimits *limits);
// Encode the signed speed for the generated FOC controller, after motor polarity.
int16_t wheel_motor_command(int target_rpm_x16, unsigned gain);

#endif
