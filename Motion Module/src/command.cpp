#include "command.h"
#include <EEPROM.h>
#include "can_bus.h"
#include "servo.h"
#include "safety.h"
#include "stop_curve.h"
// #include "homing.h"   // HOME FEATURE DISABLED for now - uncomment the lines marked "HOME" to bring it back

// ---------------- Motion commands -> wheel speeds ----------------

static bool turnBoost = false;      // 66 toggles (turbo turn)
static bool straightBoost = false;  // 65 toggles (straight + arcs)
static int32_t normalRpm = NORMAL_RPM;  // current normal speed; 61 = -RPM_STEP, 71 = +RPM_STEP. Saved in EEPROM.

struct SavedSpeed { uint32_t magic; int32_t rpm; };
static const uint32_t SAVED_SPEED_MAGIC = 0x52504D31;  // "RPM1": marks a valid saved value
static const int      SAVED_SPEED_ADDR  = 0;

void loadNormalRpm() {
  SavedSpeed s;
  EEPROM.get(SAVED_SPEED_ADDR, s);
  if (s.magic == SAVED_SPEED_MAGIC && s.rpm >= MIN_NORMAL_RPM) normalRpm = min(s.rpm, MAX_NORMAL_RPM);  // cap an older, higher value
}

static void saveNormalRpm() {
  SavedSpeed s = {SAVED_SPEED_MAGIC, normalRpm};
  EEPROM.put(SAVED_SPEED_ADDR, s);  // only rewrites bytes that changed
}

// The old module's PWM figures, signed (+ = forward), plus the scale that turns them into rpm:
// rpm = pwm * scaleRpm / scalePwm. Keeping the old figures keeps every code's left/right proportions.
struct Wheels { int pwmL; int pwmR; int32_t scaleRpm; int32_t scalePwm; };

static int pick(int boost, int normal, bool useBoost) { return useBoost ? boost : normal; }

// Which of the 3 speed tiers a code falls in; `lo` is the first code of its 10-code range.
// lo..lo+2 -> 0 (slow), lo+3..lo+5 -> 1 (mid), the rest -> 2 (fast)
static int tierOf(int cmd, int lo) {
  int off = cmd - lo;
  return off <= 2 ? 0 : off <= 5 ? 1 : 2;
}

// Arcs: the OUTER wheel keeps the straight speed, the INNER wheel runs at this % of it (slow / mid / fast tier).
// Same inner / outer ratios as the old PWM tables (33 = a firm 1:3 arc). Which wheel is inner: see arc().
static const int ARC_INNER_PCT_FWD[3] = {72, 77, 33};  // 111-130
static const int ARC_INNER_PCT_BWD[3] = {72, 60, 33};  // 211-230
static const int TURN_PWM[3][2]  = {{80, 60}, {120, 80}, {180, 120}};                                // {turbo, normal}
static const int FOLLOW_TURN_PWM[3] = {90, 130, 190};                                                // 31-50

// Straight, slow straight and arcs: boosted by 65. Old straight PWM 200 = normalRpm, PWM 255 = BOOST_RPM.
static Wheels straightGroup(int pwmL, int pwmR) {
  if (straightBoost) return {pwmL, pwmR, BOOST_RPM, 255};
  return {pwmL, pwmR, normalRpm, 200};
}

// The outer wheel IS the straight speed (100 % of NORMAL / BOOST rpm); the inner wheel (left if `leftInner`)
// is slowed below it, so going from straight to an arc only slows the inner wheel. Up to NORMAL_RPM the inner
// wheel is innerPct of the outer; above it the difference between the wheels grows by only ARC_SPEED_SCALE, so
// arcs (the sharp ones most) get gentler the faster the robot goes. The sharp tier (x7-x0) also slows BOTH
// wheels: its outer wheel never exceeds SHARP_ARC_MAX_RPM.
static Wheels arc(const int innerPct[3], int cmd, int lo, int dir, bool leftInner) {
  int tier = tierOf(cmd, lo);
  int inner = innerPct[tier];
  int32_t rpm = straightBoost ? BOOST_RPM : normalRpm;
  if (tier == 2) rpm = min(rpm, SHARP_ARC_MAX_RPM);
  int32_t turnRpm = min(rpm, NORMAL_RPM + (int32_t)lroundf((float)(rpm - NORMAL_RPM) * ARC_SPEED_SCALE));
  int outer = dir * (int)rpm;
  int slow = dir * (int)(rpm - (100 - inner) * turnRpm / 100);
  return leftInner ? Wheels{slow, outer, 1, 1} : Wheels{outer, slow, 1, 1};  // values are already rpm
}

// dir +1: L forward / R backward. Turbo: old PWM 180 = TURBO_TURN_RPM; normal starts from the straight scale at
// NORMAL_RPM and follows only TURN_SPEED_SCALE of any 61 / 71 change.
static Wheels turnInPlace(int cmd, int lo, int dir) {
  int t = tierOf(cmd, lo);
  if (turnBoost) return {dir * TURN_PWM[t][0], -dir * TURN_PWM[t][0], TURBO_TURN_RPM, 180};
  int32_t rpm = NORMAL_RPM + (int32_t)lroundf((float)(normalRpm - NORMAL_RPM) * TURN_SPEED_SCALE);
  return {dir * TURN_PWM[t][1], -dir * TURN_PWM[t][1], rpm, 200};
}

static Wheels followTurn(int cmd, int lo, int dir) {
  int p = FOLLOW_TURN_PWM[tierOf(cmd, lo)];
  return {dir * p, -dir * p, normalRpm, 200};
}

// d-pad aliases, same as the old module
static int canonicalCmd(int cmd) {
  switch (cmd) {
    case 172: return 115;
    case 174: return 125;
    case 272: return 215;
    case 274: return 225;
    default:  return cmd;
  }
}
static bool isStraightCmd(int cmd) { cmd = canonicalCmd(cmd); return cmd >= 1 && cmd <= 4; }
static bool isArcCmd(int cmd) {
  cmd = canonicalCmd(cmd);
  return (cmd >= 111 && cmd <= 130) || (cmd >= 211 && cmd <= 230);
}

// Fills `w` for a motion code. Returns false for 0 and anything that is not a motion (= stop).
static bool motionToWheels(int cmd, Wheels &w) {
  cmd = canonicalCmd(cmd);

  if (cmd >= 1 && cmd <= 4) {
    int p = cmd <= 2 ? pick(255, 200, straightBoost) : pick(150, 120, straightBoost);
    int s = (cmd == 1 || cmd == 3) ? 1 : -1;
    w = straightGroup(s * p, s * p);
    return true;
  }
  // 1 / 2 were reversed by flipping both DRIVE_CFG signs, so these rows were swapped back to keep every
  // turn and arc turning the same way as before (arcs now travel with the new 1 / 2 direction).
  if (cmd >= 11  && cmd <= 20)  { w = turnInPlace(cmd, 11, -1); return true; }  // turn left:  L back, R fwd
  if (cmd >= 21  && cmd <= 30)  { w = turnInPlace(cmd, 21, +1); return true; }  // turn right: L fwd, R back
  if (cmd >= 31  && cmd <= 40)  { w = followTurn(cmd, 31, +1);  return true; }  // same way as 21-30
  if (cmd >= 41  && cmd <= 50)  { w = followTurn(cmd, 41, -1);  return true; }  // same way as 11-20
  if (cmd >= 111 && cmd <= 120) { w = arc(ARC_INNER_PCT_FWD, cmd, 111, +1, true);  return true; }  // L slower
  if (cmd >= 121 && cmd <= 130) { w = arc(ARC_INNER_PCT_FWD, cmd, 121, +1, false); return true; }  // R slower
  if (cmd >= 211 && cmd <= 220) { w = arc(ARC_INNER_PCT_BWD, cmd, 211, -1, false); return true; }  // R slower
  if (cmd >= 221 && cmd <= 230) { w = arc(ARC_INNER_PCT_BWD, cmd, 221, -1, true);  return true; }  // L slower
  return false;
}

static int32_t wheelRpm(int pwm, const Wheels &w, int8_t sign) {
  int32_t rpm = (int32_t)sign * pwm * w.scaleRpm / w.scalePwm;
  return motorMaxRpm > 0 ? constrain(rpm, -motorMaxRpm, motorMaxRpm) : rpm;
}

static int motionCmd = 0;  // current command, 0 = stop
static uint32_t lastCmdMs = 0;

// 101/102, 201/202, 301/302, 401/402 camera locks are not used by this module. (67 is now emergency OFF.)
static bool isIgnoredCode(int v) {
  return (v % 100 == 1 || v % 100 == 2) && v >= 101 && v <= 402;
}

static bool suddenStopReq = false;  // stop at once, no S-curve (handled in updateMotion)
static const char *suddenWhy = "";  // ...why (for the serial log)
static uint8_t zeroCount = 0;       // 0 commands in a row while moving (stray-zero filter)
static int brakeCode = 0;           // single-wheel brake (62 or 72) on the current motion, 0 = none
static bool     brakeArrived[2] = {false, false};  // 62 (A) / 72 (B) has arrived...
static uint32_t brakeArrivedMs[2] = {0, 0};        // ...and when (both within BRAKE_BOTH_MS = both pressed)
static bool     brakeLock = false;  // 62 + 72 held together: stopped, motion codes ignored until both are let go

// Forget the wheel brake completely (stop, timeout, emergency)
static void resetBrakes() {
  brakeCode = 0;
  brakeArrived[0] = brakeArrived[1] = false;
  brakeLock = false;
}

// ---------------- Commands 68 / 67: emergency ON / OFF ----------------
// 68 = ON, 67 = OFF. Repeats of the same code change nothing, so it does not matter how many times the
// controller sends it.
static void setEmergencyCmd(bool on) {
  if (on == manualEmergency()) return;  // already in that state (the controller repeating the code)
  setManualEmergency(on);
  if (on) {  // ON: sudden stop, no S-curve, the drives brake at their maximum rate
    suddenStopReq = true;
    suddenWhy = "emergency";
    zeroCount = 0;
    resetBrakes();
    motionCmd = 0;
    Serial.printf("%d -> EMERGENCY ON: sudden stop, pin %u HIGH, motion ignored until %d\n", EMERGENCY_ON_CODE,
                  EMERGENCY_PIN, EMERGENCY_OFF_CODE);
  } else {
    Serial.printf("%d -> EMERGENCY OFF: pin %u %s, ready for commands\n", EMERGENCY_OFF_CODE, EMERGENCY_PIN,
                  emergency ? "stays HIGH - a DRIVE emergency is latched (a drive stopped answering on CAN); "
                              "it goes LOW once the drives answer again" : "LOW");
  }
}

// Stop now, bypassing the stray-zero filter (serial "0" / "s", terminal closed)
void stopCommand() {
  zeroCount = 0;
  resetBrakes();
  motionCmd = 0;
  lastCmdMs = millis();
}

void setCommand(int v) {
  static uint32_t boostTimer = 0;
  static int prev = 0;
  if (isIgnoredCode(v)) return;
  bool newPress = v != prev;
  prev = v;
  if (v == 61 || v == 71) {  // speed down / up, one step per press (the sender repeats the code while held)
    if (newPress) {
      normalRpm = constrain(normalRpm + (v == 71 ? RPM_STEP : -RPM_STEP), MIN_NORMAL_RPM, MAX_NORMAL_RPM);
      saveNormalRpm();
      Serial.printf("Normal speed now %ld rpm (saved)\n", (long)normalRpm);
    }
    lastCmdMs = millis();  // keep the current motion alive, like 65/66
    return;
  }
  if (v == 65 || v == 66) {  // toggles; debounced because the sender keeps repeating the code
    if (millis() - boostTimer >= 500) {
      boostTimer = millis();
      if (v == 65) straightBoost = !straightBoost;
      else         turnBoost = !turnBoost;
      Serial.printf("Boost %s, turbo turn %s\n", straightBoost ? "ON" : "OFF", turnBoost ? "ON" : "OFF");
    }
    lastCmdMs = millis();  // keep the current motion alive, like the old module
    return;
  }
  if (v == EMERGENCY_ON_CODE || v == EMERGENCY_OFF_CODE) {  // 68 = emergency ON, 67 = OFF (see config.h)
    bool on = v == EMERGENCY_ON_CODE;
    if (on != manualEmergency()) setEmergencyCmd(on);
    else if (newPress)  // nothing to change, but show that the code did arrive
      Serial.printf("%d received - emergency already %s, pin %u %s%s\n", v, on ? "ON" : "OFF", EMERGENCY_PIN,
                    (emergency || manualEmergency()) ? "HIGH" : "LOW", emergency ? " (drive emergency latched)" : "");
    return;
  }
  if (manualEmergency()) {  // emergency ON (68): every motion code (and 0, 62, 72) is ignored until 67
    lastCmdMs = millis();
    return;
  }
  // Stray-zero filter: while moving, ignore up to ZERO_IGNORE_COUNT zeros in a row (keep the motion alive)
  if (v == 0 && ZERO_FILTER && motionCmd != 0) {
    if (++zeroCount <= ZERO_IGNORE_COUNT) {
      lastCmdMs = millis();
      return;
    }
    Serial.printf("%u zeros in a row - stopping\n", zeroCount);
  } else if (v != 0 && zeroCount > 0) {
    Serial.printf("ignored %u stray 0 command(s)\n", zeroCount);  // shows how often the link glitches
  }
  zeroCount = 0;
  if (v == BRAKE_CODE_A || v == BRAKE_CODE_B) {  // wheel brake on the current motion (see config.h)
    uint8_t i = v == BRAKE_CODE_A ? 0 : 1;
    uint32_t now = millis();
    brakeArrived[i] = true;
    brakeArrivedMs[i] = now;
    lastCmdMs = now;  // keep the current motion alive; it is NOT replaced by 62 / 72
    if (!brakeLock && brakeArrived[1 - i] && now - brakeArrivedMs[1 - i] <= BRAKE_BOTH_MS) {  // both pressed
      Serial.printf("%d + %d together -> sudden stop, motion ignored until both are let go\n", BRAKE_CODE_A,
                    BRAKE_CODE_B);
      brakeLock = true;
      suddenStopReq = true;
      suddenWhy = "62 + 72";
    }
    if (brakeLock) {  // stay stopped while 62 / 72 keep arriving
      motionCmd = 0;
      brakeCode = 0;
      return;
    }
    if (motionCmd == 0) {  // command is 0 (stopping along the S-curve, or stopped): stop at once instead
      suddenStopReq = true;
      suddenWhy = v == BRAKE_CODE_A ? "62 during stop" : "72 during stop";
      brakeCode = 0;
      return;
    }
    brakeCode = v;  // one wheel (only during straight / arcs, see updateMotion)
    return;
  }
  if (brakeLock) {  // 62 + 72 still held (1 / 2 / any code may come in between): stay stopped, don't move
    uint32_t now = millis();
    if (min(now - brakeArrivedMs[0], now - brakeArrivedMs[1]) < BRAKE_LOCK_RELEASE_MS) {
      lastCmdMs = now;
      return;
    }
    brakeLock = false;
    Serial.printf("%d / %d let go - commands accepted again\n", BRAKE_CODE_A, BRAKE_CODE_B);
  }
  brakeCode = 0;  // any other code releases a single-wheel brake
  // if (v != 0 && homingActive()) homingAbort();  // HOME: a new motion command cancels the home move
  motionCmd = v;
  lastCmdMs = millis();
}

// ---------------- Speed profile (S-curve) ----------------
//
// Jerk-limited S-curve, normalised: x = 0..1 through the change, s(x) = 0..1 of the way to the new speed.
// Three phases, f = CURVE_JERK_FRACTION:
//   0 .. f      jerk-in : acceleration rises as a half-cosine 0 -> peak  (jerk rises AND falls smoothly)
//   f .. 1-f    constant acceleration at the peak
//   1-f .. 1    jerk-out: mirror of the jerk-in
// Peak acceleration P = 1 / (1 - f) (relative to the average), so for the same time it is lower than a
// smoothstep (1.5) or a 5th-order curve (1.875), while still starting and ending with zero acceleration
// and zero jerk. Over a full start -> cruise -> stop this gives the classic 7-segment S-curve profile.
static float sCurve(float x) {
  const float f = CURVE_JERK_FRACTION;
  const float P = 1.0f / (1.0f - f);
  if (x <= 0.0f) return 0.0f;
  if (x >= 1.0f) return 1.0f;
  if (x > 0.5f) return 1.0f - sCurve(1.0f - x);                                   // symmetric
  if (x < f) return 0.5f * P * (x - f / (float)M_PI * sinf((float)M_PI * x / f)); // jerk-in
  return P * (x - 0.5f * f);                                                      // constant acceleration
}
static float sCurvePeak() { return 1.0f / (1.0f - CURVE_JERK_FRACTION); }

// Acceleration rate at speed `rpm`: full rate at low speed, tapering at high speed.
static float accelRate(float rpm) {
  float p = fabsf(rpm);
  if (p <= TAPER_LOW_RPM) return ACCEL_RPM_PER_S;
  if (p >= TAPER_HIGH_RPM) return ACCEL_HIGH_RPM_PER_S;
  return ACCEL_RPM_PER_S + (ACCEL_HIGH_RPM_PER_S - ACCEL_RPM_PER_S) * (p - TAPER_LOW_RPM) / (TAPER_HIGH_RPM - TAPER_LOW_RPM);
}

// Speed-ups to high speed take a little longer: x1 up to TAPER_LOW_RPM, rising to x HIGH_ACCEL_TIME_SCALE at
// HIGH_ACCEL_FULL_RPM and above. Slowing down / stopping is not affected.
static float highAccelScale(int32_t rpm) {
  float p = (float)abs(rpm);
  if (p <= TAPER_LOW_RPM) return 1.0f;
  if (p >= HIGH_ACCEL_FULL_RPM || HIGH_ACCEL_FULL_RPM <= TAPER_LOW_RPM) return HIGH_ACCEL_TIME_SCALE;
  return 1.0f + (HIGH_ACCEL_TIME_SCALE - 1.0f) * (p - TAPER_LOW_RPM) / (HIGH_ACCEL_FULL_RPM - TAPER_LOW_RPM);
}

// Time (ms) for one wheel to go from `a` to `b` rpm. Speeding up uses accelRate at the top speed (x the
// high-speed scale); slowing down takes DECEL_TIME_RATIO of the plain time; reversing = slow down to 0,
// then speed up the other way.
static float accelMs(int32_t lo, int32_t hi) { return (float)(hi - lo) * 1000.0f / accelRate(hi); }  // 0 <= lo <= hi
static float speedUpMs(int32_t lo, int32_t hi) { return accelMs(lo, hi) * highAccelScale(hi); }
static float changeMs(int32_t a, int32_t b) {
  if ((a > 0 && b < 0) || (a < 0 && b > 0)) return DECEL_TIME_RATIO * accelMs(0, abs(a)) + speedUpMs(0, abs(b));
  int32_t ua = abs(a), ub = abs(b);
  return ub >= ua ? speedUpMs(ua, ub) : DECEL_TIME_RATIO * accelMs(ub, ua);
}

// ---- Speed-shaped acceleration (speed-ups that go above TAPER_LOW_RPM) ----
// The S-curve above sets HOW the change starts and ends (smooth jerk-in / jerk-out). For a speed-up into the
// high-speed range the speed is then shaped so the time spent on each small speed step is proportional to
// 1 / accelRate(speed): the robot pulls firmly at low speed and eases off more and more as the speed rises,
// so it glides into high speed instead of hitting it at full acceleration. The total time stays as above.
// Acceleration over one such speed-up (all transitions smooth):
//   0 -> jerk-in -> full acceleration at low speed -> easing off from TAPER_LOW_RPM -> jerk-out -> 0
static const uint8_t SHAPE_N = 32;
static float shapeP[SHAPE_N + 1];      // curve progress (0..1) at speed fraction k / SHAPE_N
static float shapeMaxSlope = 1.0f;     // steepest point relative to a plain curve (for the drive ramp)
static bool  shapeOn = false;          // the current forward-speed curve is speed-shaped

static void buildShape(float lo, float hi) {  // 0 <= lo < hi (forward speed magnitudes)
  float step = (hi - lo) / SHAPE_N, tau = 0;
  shapeP[0] = 0;
  for (uint8_t k = 1; k <= SHAPE_N; k++) {
    float va = lo + step * (k - 1), vb = lo + step * k;
    tau += step * 0.5f * (1.0f / accelRate(va) + 1.0f / accelRate(vb));  // time to cross this speed step
    shapeP[k] = tau;
  }
  shapeMaxSlope = 1.0f;
  for (uint8_t k = 1; k <= SHAPE_N; k++) shapeP[k] /= tau;
  for (uint8_t k = 0; k < SHAPE_N; k++)
    shapeMaxSlope = max(shapeMaxSlope, (1.0f / SHAPE_N) / (shapeP[k + 1] - shapeP[k]));
}

// Speed fraction (0..1) at curve progress p (0..1)
static float shapeSpeed(float p) {
  if (p <= 0.0f) return 0.0f;
  if (p >= 1.0f) return 1.0f;
  uint8_t k = 0;
  while (k < SHAPE_N - 1 && shapeP[k + 1] < p) k++;
  float seg = shapeP[k + 1] - shapeP[k];
  return ((float)k + (seg > 0.0f ? (p - shapeP[k]) / seg : 0.0f)) / SHAPE_N;
}

// ---------------- Motion loop ----------------
//
// The two wheel speeds are handled as (robot frame, + = forward, L = index 0, R = index 1):
//   forward speed  v = (L + R) / 2      steering  w = (L - R) / 2   ->   L = v + w,  R = v - w
// While moving, v follows the normal S-curve (gentle, speed-dependent, see changeMs) and w follows its own
// SHORT S-curve (STEER_RPM_PER_S). So after a turn / arc the wheels get back to equal speed almost at once
// and the robot stops curving, while its forward speed still changes smoothly (and the same the other way:
// it starts to curve as soon as an arc is commanded).
// Starting from rest, stopping, and any change where a wheel is at / goes to 0 (wheel brake 62 / 72 and its
// release) or keeps its speed (straight <-> arc: the outer wheel) use one shared curve for both wheels
// instead, so the robot starts and stops along its path, no wheel spins backwards, no wheel speeds up during
// a stop, and a wheel that is not braked / not changing keeps exactly its speed.
// Stopping does not use the fixed-time S-curve but StopCurve (stop_curve.h): fixed jerk / braking limits that
// start from the current speed AND acceleration, applied to the faster wheel; the other one follows in
// proportion.
// Reversing (forward <-> backward) is done in two phases: first exactly the stop curve down to 0 (same fast
// deceleration as the stop command, torque stays on), then the start curve up to the new direction.

static int32_t  cmdNow[NUM_DRIVES] = {0};       // drive speeds commanded right now (follows the curves)
static int32_t  rampTo[NUM_DRIVES] = {0};       // drive speeds at the end of the current curve
static int32_t  goalNow[NUM_DRIVES] = {0};      // final target of the current motion (after a reversal's stop)
static int32_t  pending[NUM_DRIVES] = {0};      // reversal: target to accelerate to once the stop phase ends
static bool     hasPending = false;
static float    rFrom[NUM_DRIVES], rTo[NUM_DRIVES];  // robot-frame wheel speeds at the start / end
static float    vFrom = 0, vTo = 0, wFrom = 0, wTo = 0;
static uint32_t durV = 0, durW = 0;             // curve lengths for forward speed and steering
static bool     sharedCurve = false;            // both wheels follow one curve (start, stop, brake)
static bool     ramping = false;
static bool     killAtEnd = false;              // this curve is a stop: cut torque when it reaches 0
static uint32_t rampStart = 0, rampTick = 0;
static uint8_t  lastBrakeMask = 0;              // wheel brake (62 / 72) of the current goal, bit 0 = L, bit 1 = R
static bool      stopping = false;              // the current curve is a stop (stopCurve instead of the S-curve)
static StopCurve stopCurve;                     // runs the faster wheel's speed down to 0
static float     stopSpeed = 0;                 // that wheel's speed when the stop began
static bool      suddenKillPending = false;    // torque cut scheduled (sudden stop, or end of a 1 / 2 stop)
static uint32_t  suddenKillAt = 0;
static uint32_t  fixedStopMs = 0;               // length of the current 1 / 2 S-curve stop
static bool      stepTurn = false;              // this curve is a stepped turn start
static bool      fixedStop = false;             // this stop is the fixed-time S-curve (stopping out of 1 / 2)
static int       lastMoveCmd = 0;               // motion command of the latest non-zero target
static int       stoppingFromCmd = 0;           // ...and of the one before the target now being started
static int32_t   stopFrom[NUM_DRIVES];          // both drive speeds when the stop began
static float     accelNow[NUM_DRIVES] = {0};    // change of the commanded drive speeds, rpm/s (0 when steady)
static uint32_t  stepMs = 0;                    // time of the last curve step

static bool allZero(const int32_t s[NUM_DRIVES]) {
  for (uint8_t i = 0; i < NUM_DRIVES; i++)
    if (s[i] != 0) return false;
  return true;
}

// Robot forward speed ((L + R) / 2, + = forward) of a set of drive speeds
static float forwardSpeed(const int32_t s[NUM_DRIVES]) {
  return (float)(s[0] * DRIVE_CFG[0].sign + s[1] * DRIVE_CFG[1].sign) * 0.5f;
}

// Forget the current motion (emergency, or the drives would not enable): everything is at 0
static void resetMotion() {
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    cmdNow[i] = goalNow[i] = 0;
    accelNow[i] = 0;
  }
  ramping = hasPending = stopping = false;
  lastBrakeMask = 0;
}

static uint32_t clampMs(float ms, uint32_t lo) { return (uint32_t)constrain(ms, (float)lo, (float)RAMP_MAX_MS); }

// Starts a stop from whatever the wheels are doing now, including a speed change that is still running.
static void startStop() {
  uint8_t ref = abs(cmdNow[1]) > abs(cmdNow[0]) ? 1 : 0;  // the faster wheel sets the braking
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    stopFrom[i] = cmdNow[i];
    rampTo[i] = 0;
  }
  stopSpeed = (float)abs(cmdNow[ref]);
  fixedStop = SCURVE_STOP && (stoppingFromCmd == 1 || stoppingFromCmd == 2);
  if (fixedStop) {
    fixedStopMs = SCURVE_STOP_MS;
    if (stoppingFromCmd == 1)  // own time, longer (softer) the faster it was going
      fixedStopMs = CMD1_STOP_MS + (uint32_t)(constrain(stopSpeed - CMD1_STOP_FROM_RPM, 0.0f, (float)MAX_NORMAL_RPM - CMD1_STOP_FROM_RPM)
                                * CMD1_STOP_EXTRA_MS_PER_RPM);
    durV = durW = fixedStopMs;
    float peak = sCurvePeak() * stopSpeed * 1000.0f / fixedStopMs;
    for (Drive &d : drives)
      if (d.online) setRamp(d, (uint32_t)max(200.0f, peak * DRIVE_RAMP_MARGIN));
    return;
  }
  float braking = cmdNow[ref] >= 0 ? -accelNow[ref] : accelNow[ref];  // + = already slowing down
  stopCurve.begin(stopSpeed, constrain(braking, -ACCEL_RPM_PER_S * 1.5f, STOP_DECEL_RPM_PER_S));

  StopCurve preview = stopCurve;  // run a copy to know how long it will take (for the log)
  uint32_t ms = RAMP_TICK_MS;
  while (ms < RAMP_MAX_MS && !preview.step(RAMP_TICK_MS / 1000.0f)) ms += RAMP_TICK_MS;
  durV = durW = ms;

  for (Drive &d : drives)
    if (d.online) setRamp(d, (uint32_t)(STOP_DECEL_RPM_PER_S * DRIVE_RAMP_MARGIN));
}

// Starts the curves from the current command to `want`. Wheels in `fastMask` were just let go by the wheel
// brake (62 / 72) while the other wheel is moving: they get back to speed on a very short S-curve
// (BRAKE_RELEASE_RPM_PER_S), so both wheels run at the same speed again almost at once (no leftover arcing).
static void startRamp(const int32_t want[NUM_DRIVES], uint8_t fastMask = 0) {
  stepTurn = false;
  bool stop = allZero(want);
  bool fromRest = allZero(cmdNow);
  stopping = stop;
  stepMs = millis() - RAMP_TICK_MS;
  if (stop) {
    startStop();
    shapeOn = false;
    rampStart = millis();
    rampTick = rampStart - RAMP_TICK_MS;  // first step goes out immediately
    ramping = true;
    killAtEnd = KILL_ON_STOP && !hasPending;  // a reversal keeps torque on through zero
    if (hasPending)
      Serial.printf("cmd %d -> reverse: stop in %lu ms, then L %ld rpm, R %ld rpm\n", motionCmd, (unsigned long)durV,
                    (long)pending[0], (long)pending[1]);
    else
      Serial.printf("cmd %d -> stop from %ld rpm in %lu ms\n", motionCmd, (long)stopSpeed, (unsigned long)durV);
    return;
  }
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    rFrom[i] = (float)(cmdNow[i] * DRIVE_CFG[i].sign);
    rTo[i] = (float)(want[i] * DRIVE_CFG[i].sign);
    rampTo[i] = want[i];
  }
  // In-place turn 11-30 from standstill at a raised speed: start slow and add speed every TURN_STEP_MS.
  // (Not for driving / arc -> turn: there the robot is moving, so fromRest is false.)
  int32_t turnTarget = abs(want[0]);
  if (fromRest && motionCmd >= 11 && motionCmd <= 30 && (normalRpm > NORMAL_RPM || turnBoost) &&
      turnTarget > TURN_STEP_START_RPM) {
    stepTurn = true;
    durV = durW = (uint32_t)((turnTarget - TURN_STEP_START_RPM + TURN_STEP_RPM - 1) / TURN_STEP_RPM) * TURN_STEP_MS;
    for (Drive &d : drives)  // drive ramp a bit above the step rate, so the steps blend into one smooth climb
      if (d.online) setRamp(d, (uint32_t)(TURN_STEP_RPM * 1000.0f / TURN_STEP_MS * DRIVE_RAMP_MARGIN));
    shapeOn = false;
    rampStart = millis();
    rampTick = rampStart - RAMP_TICK_MS;
    ramping = true;
    killAtEnd = false;
    Serial.printf("cmd %d -> turn %ld rpm, stepping up over %lu ms\n", motionCmd, (long)turnTarget, (unsigned long)durV);
    return;
  }
  vFrom = (rFrom[0] + rFrom[1]) * 0.5f;  wFrom = (rFrom[0] - rFrom[1]) * 0.5f;
  vTo   = (rTo[0] + rTo[1]) * 0.5f;      wTo   = (rTo[0] - rTo[1]) * 0.5f;

  // A wheel that keeps its speed (straight <-> arc: the outer wheel) or is at / goes to 0 (wheel brake 62 / 72
  // and its release): the v / w split would move it off that speed, so both wheels share one curve instead.
  bool wheelFixed = false;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) wheelFixed |= rFrom[i] == rTo[i] || rFrom[i] == 0.0f || rTo[i] == 0.0f;

  bool fast = false;  // brake release
  sharedCurve = fromRest || wheelFixed;
  if (sharedCurve) {  // one shared curve: each wheel goes straight to its target
    float t = 0;
    for (uint8_t i = 0; i < NUM_DRIVES; i++) {
      bool f = !fromRest && (fastMask & (1u << i));
      fast |= f;
      t = max(t, f ? fabsf((float)(want[i] - cmdNow[i])) * 1000.0f / BRAKE_RELEASE_RPM_PER_S
                   : changeMs(cmdNow[i], want[i]));
    }
    durV = durW = fromRest ? (canonicalCmd(motionCmd) == 2 ? CMD2_START_RAMP_MS : START_RAMP_MS) : clampMs(t, fast ? BRAKE_RELEASE_MIN_MS : RAMP_MIN_MS);
  } else {                 // moving -> moving: smooth forward speed, fast steering
    durV = clampMs(changeMs((int32_t)lroundf(vFrom), (int32_t)lroundf(vTo)), RAMP_MIN_MS);
    durW = clampMs(fabsf(wTo - wFrom) * 1000.0f / STEER_RPM_PER_S, STEER_MIN_MS);
  }

  // Driving or arcing -> in-place turn (11-30): shed the forward speed on one S-curve, longer the faster it is,
  // so the heavy front end does not tip the robot
  if (motionCmd >= 11 && motionCmd <= 30 && fabsf(vFrom) >= 1.0f) {
    sharedCurve = true;
    bool back = vFrom < 0.0f;  // backward (2, 211-230) may brake harder: it does not load the heavy front the same way
    durV = durW = clampMs(fabsf(vFrom) * 1000.0f / (back ? TURN_ENTRY_BACK_RPM_PER_S : TURN_ENTRY_RPM_PER_S),
                          back ? TURN_ENTRY_BACK_MIN_MS : TURN_ENTRY_MIN_MS);
  }

  // Command 1 speeds up CMD1_ACCEL_SCALE x faster
  if (!fast && canonicalCmd(motionCmd) == 1 && fabsf(vTo) > fabsf(vFrom)) {
    durV = (uint32_t)((float)durV / CMD1_ACCEL_SCALE);
    if (sharedCurve) durW = durV;
  }

  // Speeding up (same direction) into the high-speed range: ease off as the speed rises (see buildShape)
  float vLo = fabsf(vFrom), vHi = fabsf(vTo);
  shapeOn = !fast && vHi > vLo && vHi > TAPER_LOW_RPM && (vFrom == 0.0f || (vFrom > 0.0f) == (vTo > 0.0f));
  if (shapeOn) buildShape(vLo, vHi);
  float slopeV = shapeOn ? shapeMaxSlope : 1.0f;
  float slopeW = shapeOn && sharedCurve ? shapeMaxSlope : 1.0f;

  // The drive's own ramp just above the steepest point of this wheel's curve: it follows the curve and
  // joins the 10 ms steps with straight lines instead of jumping at each step.
  float peak = sCurvePeak() * (fabsf(vTo - vFrom) * 1000.0f / (float)durV * slopeV +
                               fabsf(wTo - wFrom) * 1000.0f / (float)durW * slopeW);
  for (Drive &d : drives)
    if (d.online) setRamp(d, (uint32_t)max(200.0f, peak * DRIVE_RAMP_MARGIN));

  rampStart = millis();
  rampTick = rampStart - RAMP_TICK_MS;  // first step goes out immediately
  ramping = true;
  killAtEnd = false;
  if (fromRest || fast)
    Serial.printf("cmd %d -> L %ld rpm, R %ld rpm, %s in %lu ms%s\n", motionCmd, (long)want[0], (long)want[1],
                  fromRest ? "start" : "brake release", (unsigned long)durV,
                  shapeOn ? " (easing off at high speed)" : "");
  else
    Serial.printf("cmd %d -> L %ld rpm, R %ld rpm, speed in %lu ms%s, steering in %lu ms\n", motionCmd,
                  (long)want[0], (long)want[1], (unsigned long)durV, shapeOn ? " (easing off at high speed)" : "",
                  (unsigned long)durW);
}

// One step along the curves (every RAMP_TICK_MS); at the end, cuts torque if this was a stop.
static void rampStep() {
  if (millis() - rampTick < RAMP_TICK_MS) return;
  rampTick = millis();
  float dt = constrain((float)(rampTick - stepMs) / 1000.0f, 0.001f, 0.05f);  // a late loop must not jump
  stepMs = rampTick;
  int32_t before[NUM_DRIVES];
  for (uint8_t i = 0; i < NUM_DRIVES; i++) before[i] = cmdNow[i];

  bool done;
  if (stopping) {
    float speed;  // the faster wheel's speed right now
    if (fixedStop) {
      uint32_t t = millis() - rampStart;
      done = t >= fixedStopMs;
      speed = done ? 0.0f : stopSpeed * (1.0f - sCurve((float)t / fixedStopMs));
    } else {
      done = stopCurve.step(dt);
      speed = stopCurve.v;
    }
    float k = stopSpeed > 0.0f ? speed / stopSpeed : 0.0f;  // both wheels in proportion
    for (uint8_t i = 0; i < NUM_DRIVES; i++) cmdNow[i] = done ? 0 : (int32_t)lroundf((float)stopFrom[i] * k);
  } else if (stepTurn) {
    int32_t target = abs(rampTo[0]);
    int32_t speed = TURN_STEP_START_RPM + (int32_t)((millis() - rampStart) / TURN_STEP_MS) * TURN_STEP_RPM;
    done = speed >= target;
    for (uint8_t i = 0; i < NUM_DRIVES; i++)
      cmdNow[i] = done ? rampTo[i] : (rampTo[i] > 0 ? speed : -speed);
  } else {
    float t = (float)(millis() - rampStart);
    float xv = t / (float)durV, xw = t / (float)durW;
    done = xv >= 1.0f && xw >= 1.0f;
    float sv = sCurve(xv);
    if (shapeOn) sv = shapeSpeed(sv);           // speed-up into high speed: ease off as the speed rises
    float sw = sharedCurve ? sv : sCurve(xw);   // shared curve: both wheels stay in proportion
    float v = vFrom + (vTo - vFrom) * sv;
    float w = wFrom + (wTo - wFrom) * sw;
    for (uint8_t i = 0; i < NUM_DRIVES; i++) {
      if (done) { cmdNow[i] = rampTo[i]; continue; }
      float r = i == 0 ? v + w : v - w;
      // A wheel never turns the other way unless it starts or ends that way
      if (rFrom[i] >= 0 && rTo[i] >= 0) r = max(r, 0.0f);
      else if (rFrom[i] <= 0 && rTo[i] <= 0) r = min(r, 0.0f);
      if (motorMaxRpm > 0) r = constrain(r, -(float)motorMaxRpm, (float)motorMaxRpm);
      cmdNow[i] = (int32_t)lroundf(r) * DRIVE_CFG[i].sign;
    }
  }
  for (uint8_t i = 0; i < NUM_DRIVES; i++) accelNow[i] = done ? 0.0f : (float)(cmdNow[i] - before[i]) / dt;
  applySpeeds(cmdNow);
  if (!done) return;
  ramping = stopping = false;
  if (hasPending) {  // reversal: the stop phase is done, now the start curve in the new direction
    hasPending = false;
    startRamp(pending);
    return;
  }
  if (killAtEnd && fixedStop) {  // 1 / 2: the motors lag a little, so cut torque shortly after, not at once
    suddenKillPending = true;
    suddenKillAt = millis() + STOP_HOLD_MS;
  } else if (killAtEnd) {
    writeControlwordAll(0x0000);  // zero speed is already applied; now cut the power stage
    Serial.println("Drives disabled (stop)");
  }
}

// ---------------- Sudden stop (command 68) ----------------
// No S-curve: zero speed goes out at once and the drives' own ramp is set to its maximum
// (HARD_STOP_RPM_PER_S), so each motor brakes as hard as the drive allows (its torque limit).
// The drives keep torque on while braking; with KILL_ON_STOP they are disabled SUDDEN_STOP_KILL_MS later.

static void suddenStop() {
  static const int32_t zero[NUM_DRIVES] = {0};
  bool wasMoving = ramping || !allZero(cmdNow);
  resetMotion();             // forget any curve / reversal in progress
  if (!wasMoving) return;    // already stopped (the sender may repeat 68)
  setHardStopRamps();        // drive-side ramp to maximum first...
  applySpeeds(zero);         // ...then zero speed on both drives at the same instant
  suddenKillPending = KILL_ON_STOP;
  suddenKillAt = millis() + SUDDEN_STOP_KILL_MS;
  Serial.printf("SUDDEN STOP (%s)\n", suddenWhy);
}

// After a sudden stop: cut torque once the motors have had time to brake (unless a new motion started)
static void suddenKillTick() {
  if (!suddenKillPending || (int32_t)(millis() - suddenKillAt) < 0) return;
  suddenKillPending = false;
  if (ramping || !allZero(cmdNow)) return;
  writeControlwordAll(0x0000);
  Serial.println("Drives disabled (delayed, after stop)");
}

// Starts moving towards a new target `want`. The wheel in `brakeMask` (bit 0 = L, bit 1 = R) is stopped at
// once (wheel brake 62 / 72): its target is 0 and its drive brakes at its maximum rate.
static void beginMotion(const int32_t want[NUM_DRIVES], uint8_t brakeMask = 0) {
  static const int32_t zero[NUM_DRIVES] = {0};
  suddenKillPending = false;  // a new motion takes over
  uint8_t released = lastBrakeMask & ~brakeMask;  // wheels the brake just let go: back to speed fast
  lastBrakeMask = brakeMask;
  stoppingFromCmd = lastMoveCmd;
  if (!allZero(want)) lastMoveCmd = canonicalCmd(motionCmd);
  for (uint8_t i = 0; i < NUM_DRIVES; i++) goalNow[i] = want[i];

  if (brakeMask) {
    hasPending = false;
    for (uint8_t i = 0; i < NUM_DRIVES; i++)
      if (brakeMask & (1u << i)) cmdNow[i] = 0;  // braked wheel: 0 right now, no curve
    startRamp(want, released);  // the other wheel just continues to its target (shared curve, a wheel is at 0)
    for (uint8_t i = 0; i < NUM_DRIVES; i++)
      if ((brakeMask & (1u << i)) && drives[i].online) setRamp(drives[i], HARD_STOP_RPM_PER_S);
    Serial.printf("cmd %d -> BRAKE %s wheel\n", brakeCode, brakeMask == 0x1 ? "LEFT" : "RIGHT");
    return;  // rampStep() sends the 0 for the braked wheel straight away
  }

  bool decelToZero = ramping && allZero(rampTo);  // a stop (or a reversal's stop phase) is already running

  if (allZero(want)) {  // stop
    hasPending = false;
    if (decelToZero) {  // keep the running stop curve (restarting it would cause a hiccup)
      killAtEnd = KILL_ON_STOP;
      Serial.printf("cmd %d -> stop (continuing)\n", motionCmd);
      return;
    }
    startRamp(want);
    return;
  }

  if (forwardSpeed(cmdNow) * forwardSpeed(want) < 0.0f) {  // forward <-> backward
    for (uint8_t i = 0; i < NUM_DRIVES; i++) pending[i] = want[i];
    hasPending = true;
    if (decelToZero) {  // already braking to 0: keep that curve, just accelerate the new way afterwards
      killAtEnd = false;
      Serial.printf("cmd %d -> reverse (continuing stop), then L %ld rpm, R %ld rpm\n", motionCmd, (long)want[0],
                    (long)want[1]);
      return;
    }
    startRamp(zero);  // phase 1: the same curve as a stop command
    return;
  }

  hasPending = false;
  startRamp(want, released);
}

// Turns the current command into drive targets. Call every loop().
void updateMotion() {
  static uint32_t lastSend = 0;
  static uint32_t retryAt = 0;

  if (emergency) {  // already stopped by enterEmergency(); start clean after the restart
    resetMotion();
    suddenStopReq = suddenKillPending = false;
    resetBrakes();
    return;
  }
  if (suddenStopReq) {  // 68: before anything else, no waiting
    suddenStopReq = false;
    suddenStop();
  }
  suddenKillTick();
  if ((int32_t)(millis() - retryAt) < 0) return;  // servos failed to enable recently
  if (motionCmd != 0 && millis() - lastCmdMs > COMMAND_TIMEOUT_MS) {
    Serial.printf("No command for %lu ms - stopping\n", (unsigned long)COMMAND_TIMEOUT_MS);
    motionCmd = 0;
    resetBrakes();
  }

  Wheels w = {0, 0, normalRpm, 200};
  if (!motionToWheels(motionCmd, w)) w = {0, 0, normalRpm, 200};
  int32_t want[NUM_DRIVES] = {wheelRpm(w.pwmL, w, DRIVE_CFG[0].sign), wheelRpm(w.pwmR, w, DRIVE_CFG[1].sign)};

  // Wheel brake (62 / 72 held): one motor stops, which one depends on the motion (table in config.h)
  uint8_t brakeMask = 0;
  if (brakeCode != 0) {
    bool a = brakeCode == BRAKE_CODE_A;
    char side = 0;
    if (isStraightCmd(motionCmd)) side = a ? BRAKE_A_STRAIGHT : BRAKE_B_STRAIGHT;
    else if (isArcCmd(motionCmd)) side = a ? BRAKE_A_ARC : BRAKE_B_ARC;
    brakeMask = side == 'L' ? 0x1 : side == 'R' ? 0x2 : 0;  // bit 0 = DRIVE_CFG[0] (left), bit 1 = right
    for (uint8_t i = 0; i < NUM_DRIVES; i++)
      if (brakeMask & (1u << i)) want[i] = 0;
  }
  bool moving = want[0] != 0 || want[1] != 0;

  // New target? (compared with where the current motion is finally heading)
  bool newGoal = false;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) newGoal |= want[i] != goalNow[i];

  if (newGoal) {
    if (moving && !allEnabled() && !servoEnableAll()) {  // starting from a stop with the drives disabled
      Serial.println("Servos would not enable - holding stop, retrying");
      resetMotion();
      retryAt = millis() + 1000;
      return;
    }
    beginMotion(want, brakeMask);
  }

  if (ramping) {
    rampStep();
    lastSend = millis();
    return;
  }

  // At speed: keep re-sending the target (also re-enables a drive that faulted)
  if (moving && millis() - lastSend >= REFRESH_MS) {
    lastSend = millis();
    if (!setSpeeds(want)) {
      Serial.println("Servos would not enable - holding stop, retrying");
      resetMotion();
      retryAt = millis() + 1000;
    }
  }
}

int32_t currentNormalRpm() { return normalRpm; }

CommandStatus commandStatus() {
  CommandStatus s = {};
  Wheels w;
  s.cmd = motionCmd;
  s.knownMotion = motionToWheels(motionCmd, w);
  s.brakeCode = brakeCode;
  s.brakeMask = brakeCode != 0 ? lastBrakeMask : 0;
  s.brakeLock = brakeLock;
  s.ramping = ramping;
  s.straightBoost = straightBoost;
  s.turnBoost = turnBoost;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    // a reversal's final target is already in goalNow while the stop phase runs
    s.goal[i] = goalNow[i] * DRIVE_CFG[i].sign;
    s.now[i] = cmdNow[i] * DRIVE_CFG[i].sign;
  }
  return s;
}

// sudo stty -F /dev/ttyACM0 115200 raw -echo && sudo cat /dev/ttyACM0