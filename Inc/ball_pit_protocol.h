// Ball-pit motor protocol v1. Include this same file in the assisted Pi build.
// Four little-endian words: header, signed steer, signed speed, XOR of all three.
// Only DRIVE permits nonzero axes. Unallocated stop headers are invalid.
#pragma once
#include <stdint.h>
enum {
  PIT_DRIVE = 0xabcd,
  PIT_EMERGENCY = 0xabce,
  PIT_STOP_BASE = 0xac00,
  PIT_ROLL = 0,
  PIT_B90 = 1,
  PIT_MAX = 214,
  PIT_ID_MASK = 0x1f00,
  PIT_SLOWING = 0x2000,
  PIT_SETTLED = 0x4000,
  PIT_RELEASED = 0x8000
};
// Strength 1..213 adds 0..212 thousandths of m/s² to B90. 214 is the ceiling.
#define PIT_RISE_S 0.8
#define PIT_B90_DECEL ((2.5 / 3.6) / (1.8 / (2.5 / 3.6) - PIT_RISE_S))
static inline double pit_deceleration(unsigned strength) {
  return strength == PIT_MAX ? 0.60 : PIT_B90_DECEL + (strength ? strength - 1 : 0) * 0.001;
}
static inline uint16_t pit_header(unsigned strength) {
  if (!strength)
    return PIT_DRIVE;
  if (strength == PIT_MAX)
    return PIT_EMERGENCY;
  return strength < PIT_MAX ? PIT_STOP_BASE + strength - 1 : 0;
}
static inline unsigned pit_stop(uint16_t header) {
  if (header == PIT_EMERGENCY)
    return PIT_MAX;
  return header >= PIT_STOP_BASE && header < PIT_STOP_BASE + PIT_MAX - 1 ? header - PIT_STOP_BASE + 1
                                                                         : PIT_ROLL;
}
// Unknown track builds cannot establish assisted compatibility.
static inline unsigned pit_profile(unsigned mm) {
  return mm == 1000 ? 1 : mm == 600 ? 2 : 0;
}
