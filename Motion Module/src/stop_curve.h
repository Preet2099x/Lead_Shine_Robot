#pragma once
// Jerk-limited stop from ANY speed. Unlike a fixed-time curve it works with fixed braking limits, so it needs
// no per-speed tuning: a faster robot simply brakes for longer.
//
//   1. brake-in : braking builds up from whatever the robot was doing (even speeding up) at a limited jerk
//   2. full     : constant STOP_DECEL_RPM_PER_S
//   3. landing  : braking is eased off at the same jerk, so it arrives gently without creeping. It blends
//                 into braking = speed / STOP_TAIL_MS for the last bit; below STOP_END_RPM the wheel is set to 0
#include <math.h>
#include "config.h"

struct StopCurve {
  float v;  // speed still to lose, motor rpm, >= 0
  float a;  // braking right now, rpm/s (+ = slowing down, - = still speeding up)

  void begin(float speed, float braking) {
    v = speed;
    a = braking < STOP_DECEL_RPM_PER_S ? braking : STOP_DECEL_RPM_PER_S;
  }

  // Advances by dt seconds. Returns true once stopped (v = 0).
  bool step(float dt) {
    const float jerk = STOP_DECEL_RPM_PER_S * 1000.0f / STOP_JERK_MS;  // rpm/s per second
    // Most braking that can still be eased off in time: solves v = a * tail + a^2 / (2 * jerk)
    const float jt = jerk * STOP_TAIL_MS / 1000.0f;
    const float land = jt * (sqrtf(1.0f + 2.0f * v * 1000.0f / (jt * STOP_TAIL_MS)) - 1.0f);
    const float want = land < STOP_DECEL_RPM_PER_S ? land : STOP_DECEL_RPM_PER_S;
    if (a < want) {
      a += jerk * dt;
      if (a > want) a = want;
    } else {
      a -= 1.25f * jerk * dt;  // a little quicker than the landing itself, so it can catch up with it
      if (a < want) a = want;
    }
    v -= a * dt;
    if (v > STOP_END_RPM) return false;
    v = 0;
    return true;
  }
};
