#include "homing.h"
#include "var.h"
#include "can_bus.h"
#include "servo.h"
#include "feedback.h"
#include "command.h"

// Moves both drives to the zero of the wheel angle that the live print shows. The drives are switched to
// Profile Position mode (6060h = 1) for the move, with an absolute target (607Ah = actual 6064h + offset),
// then back to Profile Velocity. Position is checked against the encoder feedback, not the drive's status bit.
static const uint32_t HOME_RPM            = 300;    // motor rpm during the move (same unit as the drive commands; wheel = this / GEAR_RATIO)
static const uint32_t HOME_ACCEL_RPM_PER_S = 1000;  // ramp up and down
// Two targets (chosen when starting): angle only = shortest way to wheel angle 0 (at most half a wheel turn);
// full = back to where the travel counter was zeroed (angle 0 AND revolutions 0).
static bool           unwindAll           = false;
static const double   HOME_TOL_MOTOR_DEG  = 3.0;    // "arrived" when within this many motor degrees...
static const double   HOME_TOL_RPM        = 3.0;    // ...and slower than this
static const uint32_t HOME_SETTLE_MS      = 200;    // ...for this long

enum HomeState { H_IDLE, H_WAIT_STOP, H_MOVING };
static HomeState state = H_IDLE;
static uint32_t  stateStart = 0;
static uint32_t  timeoutMs = 0;
static uint32_t  doneSince = 0;
static int64_t   targetTotal[NUM_DRIVES];

bool homingActive() { return state != H_IDLE; }

static const char *sideName(uint8_t i) { return i == 0 ? "L" : "R"; }

static void restoreVelocityMode(bool hardStop) {
  writeControlwordAll(0x000F);   // clear the position-mode bits
  for (Drive &d : drives) {
    if (!d.online) continue;
    sdoWrite(d, OD_MODE_OF_OP, 0, MODE_PROFILE_VELOCITY, 1);
    setRamp(d, hardStop ? HARD_STOP_RPM_PER_S : RAMP_RPM_PER_S);
  }
  zeroAllTargets();              // stay enabled, holding position at zero speed
}

static void finish(const char *why, bool hardStop) {
  state = H_IDLE;
  restoreVelocityMode(hardStop);
  Serial.printf("home: %s", why);
  for (uint8_t i = 0; i < NUM_DRIVES; i++)
    if (feedbackValid(i)) Serial.printf("  | %s wheel angle now %.3f deg (total %.3f)", sideName(i), fmod(wheelDegrees(i), 360.0), wheelDegrees(i));
  Serial.println();
}

void homingAbort() {
  if (state == H_IDLE) return;
  if (state == H_MOVING) writeControlwordAll(0x010F);  // halt: decelerate to a stop
  finish("aborted", true);
}

bool homingStart(bool full) {
  unwindAll = full;
  if (state != H_IDLE) { Serial.println("home: already running (s to abort)"); return false; }
  if (emergency) { Serial.println("home: refused - emergency latched"); return false; }
  for (uint8_t i = 0; i < NUM_DRIVES; i++)
    if (!drives[i].online || !feedbackValid(i)) { Serial.printf("home: refused - no feedback from %s\n", sideName(i)); return false; }
  setCommand(0);
  state = H_WAIT_STOP;
  stateStart = millis();
  Serial.printf("home: stopping, then moving both wheels to %s (s to abort)\n",
                full ? "angle 0 AND 0 revolutions (full return)" : "angle 0 (shortest way)");
  return true;
}

static bool startMove() {
  if (!servoEnableAll()) { finish("failed - servos would not enable", true); return false; }

  double maxMotorDeg = 0;
  int32_t cmdTarget[NUM_DRIVES];
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    Drive &d = drives[i];
    double wheelRevCounts = (double)d.posPerRev * GEAR_RATIO;
    int64_t deltaEnc;
    if (unwindAll) {
      deltaEnc = -d.totalCounts;
    } else {
      double r = fmod((double)d.totalCounts, wheelRevCounts);
      if (r > wheelRevCounts / 2) r -= wheelRevCounts;
      else if (r < -wheelRevCounts / 2) r += wheelRevCounts;
      deltaEnc = -llround(r);
    }
    targetTotal[i] = d.totalCounts + deltaEnc;
    int32_t deltaCmd = (int32_t)llround((double)deltaEnc * (double)d.countsPerRev / (double)d.posPerRev);
    int32_t actual;
    if (!sdoRead(d, OD_POSITION_ACTUAL, 0, actual)) { finish("failed - could not read 6064h", true); return false; }
    cmdTarget[i] = (int32_t)((uint32_t)actual + (uint32_t)deltaCmd);   // absolute target, wrap-safe
    double motorDeg = fabs((double)deltaEnc) * 360.0 / (double)d.posPerRev;
    maxMotorDeg = max(maxMotorDeg, motorDeg);
    double signedMotorDeg = (double)deltaEnc * d.sign * 360.0 / (double)d.posPerRev;   // + = robot forward
    Serial.printf("home %s: moving %.3f motor deg (%.3f wheel deg)\n", sideName(i), signedMotorDeg, signedMotorDeg / GEAR_RATIO);
  }

  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    Drive &d = drives[i];
    sdoWrite(d, OD_MODE_OF_OP, 0, MODE_PROFILE_POSITION, 1);
    setRamp(d, HOME_ACCEL_RPM_PER_S);
    sdoWrite(d, OD_PROFILE_VEL, 0, (uint32_t)((uint64_t)HOME_RPM * d.countsPerRev / 60), 4);
    sdoWrite(d, OD_TARGET_POS, 0, (uint32_t)cmdTarget[i], 4);
  }
  writeControlwordAll(0x000F);   // new set-point bit low...
  writeControlwordAll(0x001F);   // ...then high = start the move (absolute)

  timeoutMs = (uint32_t)(maxMotorDeg / (HOME_RPM * 6.0) * 1000.0 * 1.5) + 3000;
  doneSince = 0;
  stateStart = millis();
  state = H_MOVING;
  return true;
}

void homingTick() {
  if (state == H_IDLE) return;
  if (emergency) { state = H_IDLE; Serial.println("home: aborted - emergency"); return; }

  if (state == H_WAIT_STOP) {
    if (millis() - stateStart < RAMP_MIN_MS + 300) return;    // let the S-curve stop finish (then wait for still)
    bool still = true;
    for (uint8_t i = 0; i < NUM_DRIVES; i++) {
      still &= feedbackValid(i) && fabs(liveRpm(i)) < 5.0;
    }
    if (!still) {
      if (millis() - stateStart > RAMP_MAX_MS + 1500) finish("failed - robot did not stop", true);
      return;
    }
    startMove();
    return;
  }

  // H_MOVING
  bool arrived = true;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    Drive &d = drives[i];
    if (!feedbackValid(i)) { arrived = false; continue; }
    double errDeg = fabs((double)(d.totalCounts - targetTotal[i])) * 360.0 / (double)d.posPerRev;
    arrived &= errDeg <= HOME_TOL_MOTOR_DEG && fabs(motorRpm(i)) < HOME_TOL_RPM;
  }
  if (arrived) {
    if (doneSince == 0) doneSince = millis();
    if (millis() - doneSince >= HOME_SETTLE_MS) finish("done", false);
  } else {
    doneSince = 0;
    if (millis() - stateStart > timeoutMs) finish("timeout - did not reach zero", true);
  }
}
