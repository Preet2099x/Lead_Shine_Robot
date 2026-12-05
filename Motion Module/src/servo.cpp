#include "servo.h"
#include "can_bus.h"

// ---------------- DS402 state machine ----------------


static Ds402State decodeState(uint16_t sw) {
  if ((sw & 0x4F) == 0x00) return ST_NOT_READY;
  if ((sw & 0x4F) == 0x40) return ST_SWITCH_ON_DISABLED;
  if ((sw & 0x6F) == 0x21) return ST_READY;
  if ((sw & 0x6F) == 0x23) return ST_SWITCHED_ON;
  if ((sw & 0x6F) == 0x27) return ST_OP_ENABLED;
  if ((sw & 0x6F) == 0x07) return ST_QUICK_STOP;
  if ((sw & 0x4F) == 0x0F) return ST_FAULT_REACTION;
  if ((sw & 0x4F) == 0x08) return ST_FAULT;
  return ST_UNKNOWN;
}

static const char *stateName(Ds402State s) {
  switch (s) {
    case ST_NOT_READY:          return "Not ready to switch on";
    case ST_SWITCH_ON_DISABLED: return "Switch on disabled";
    case ST_READY:              return "Ready to switch on";
    case ST_SWITCHED_ON:        return "Switched on";
    case ST_OP_ENABLED:         return "Operation enabled";
    case ST_QUICK_STOP:         return "Quick stop active";
    case ST_FAULT_REACTION:     return "Fault reaction active";
    case ST_FAULT:              return "Fault";
    default:                    return "Unknown";
  }
}

bool readState(const Drive &d, Ds402State &state) {
  int32_t sw;
  if (!sdoRead(d, OD_STATUSWORD, 0, sw)) return false;
  state = decodeState((uint16_t)sw);
  return true;
}

// Waits until every online drive reaches the wanted state
static bool waitAllForState(Ds402State wanted, uint32_t timeoutMs) {
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    bool all = true;
    for (Drive &d : drives) {
      Ds402State s;
      if (d.online && !(readState(d, s) && s == wanted)) all = false;
    }
    if (all) return true;
    delay(5);
  }
  for (Drive &d : drives) {
    Ds402State s = ST_UNKNOWN;
    if (d.online && readState(d, s) && s != wanted)
      Serial.printf("CAN%u node %u: timeout waiting for '%s' (is '%s')\n", d.port, d.id, stateName(wanted), stateName(s));
  }
  return false;
}

void writeControlwordAll(uint16_t cw) {
  for (Drive &d : drives)
    if (d.online) sdoWrite(d, OD_CONTROLWORD, 0, cw, 2);
}

static void printDriveError(const Drive &d) {
  int32_t err;
  if (sdoRead(d, OD_ERROR_CODE, 0, err))
    Serial.printf("CAN%u node %u: drive error code (603Fh) 0x%04X - see manual chapter 7\n", d.port, d.id, (uint16_t)err);
}

static int32_t rpmToCounts(const Drive &d, int32_t rpm) {
  return (int32_t)((int64_t)rpm * d.countsPerRev / 60);
}

static uint32_t rampToCounts(const Drive &d, uint32_t rpmPerS) {
  return (uint32_t)((uint64_t)rpmPerS * d.countsPerRev / 60);
}

bool anyOnline() {
  for (Drive &d : drives)
    if (d.online) return true;
  return false;
}

// ---------------- Speeds and ramps ----------------

static void sendRpdo1(const Drive &d, int32_t counts) {
  CAN_message_t m;
  m.id = 0x200u + d.id;
  m.len = 4;
  m.buf[0] = (uint8_t)counts;
  m.buf[1] = (uint8_t)(counts >> 8);
  m.buf[2] = (uint8_t)(counts >> 16);
  m.buf[3] = (uint8_t)(counts >> 24);
  canWrite(d.port, m);
}

// Applies rpm[i] to drives[i] at the same instant (RPDOs first, then one SYNC per bus).
void applySpeeds(const int32_t rpm[NUM_DRIVES]) {
  bool syncOnPort[3] = {false, false, false};
  uint8_t framesOnPort[3] = {0, 0, 0};
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    Drive &d = drives[i];
    if (!d.online) continue;
    int32_t counts = rpmToCounts(d, rpm[i]);
    if (d.rpdoType != 0) {
      sendRpdo1(d, counts);
      framesOnPort[d.port]++;
      if (d.rpdoType == 1) syncOnPort[d.port] = true;
    } else {
      sdoWrite(d, OD_TARGET_VEL, 0, (uint32_t)counts, 4);
    }
    d.targetRpm = rpm[i];
  }
  if (syncOnPort[1] || syncOnPort[2]) {
    // SYNC (ID 0x080) wins bus arbitration over RPDOs (0x200+id), so let the RPDOs leave the
    // controllers first; then SYNC on both buses back to back makes every drive apply together.
    waitFramesOnBus(max(framesOnPort[1], framesOnPort[2]));
    if (syncOnPort[1]) sendSync(1);
    if (syncOnPort[2]) sendSync(2);
  }
}

void zeroAllTargets() {
  int32_t zero[NUM_DRIVES] = {0};
  applySpeeds(zero);
}

// Writes 6083h / 6084h only when they change. Both are set to the same value: depending on the drive,
// slowing down while reversing can count as "acceleration", so a stop must not depend on 6084h alone.
void setRamp(Drive &d, uint32_t rpmPerS) {
  uint32_t counts = rampToCounts(d, rpmPerS);
  if (counts == 0) counts = 1;
  if (counts != d.accelCounts && sdoWrite(d, OD_PROFILE_ACCEL, 0, counts, 4)) d.accelCounts = counts;
  if (counts != d.decelCounts && sdoWrite(d, OD_PROFILE_DECEL, 0, counts, 4)) d.decelCounts = counts;
}

void setHardStopRamps() {
  for (Drive &d : drives)
    if (d.online) setRamp(d, HARD_STOP_RPM_PER_S);
}

// ---------------- Enable / disable ----------------

static void faultResetAll() {
  for (Drive &d : drives) {
    Ds402State s;
    if (!d.online || !readState(d, s)) continue;
    if (s != ST_FAULT && s != ST_FAULT_REACTION) continue;
    printDriveError(d);
    Serial.printf("CAN%u node %u: clearing fault\n", d.port, d.id);
    sdoWrite(d, OD_CONTROLWORD, 0, 0x0000, 2);
    sdoWrite(d, OD_CONTROLWORD, 0, 0x0080, 2);  // rising edge of bit 7 = fault reset
  }
  delay(50);
  writeControlwordAll(0x0000);
}

bool allEnabled() {
  for (Drive &d : drives) {
    Ds402State s;
    if (d.online && !(readState(d, s) && s == ST_OP_ENABLED)) return false;
  }
  return true;
}

bool servoEnableAll() {
  if (!anyOnline()) return false;
  if (allEnabled()) return true;
  faultResetAll();

  zeroAllTargets();  // never enable with a stale speed command
  for (Drive &d : drives)
    if (d.online) sdoWrite(d, OD_MODE_OF_OP, 0, MODE_PROFILE_VELOCITY, 1);

  writeControlwordAll(0x0006);                       // Shutdown -> Ready to switch on
  if (!waitAllForState(ST_READY, 1000)) return false;
  writeControlwordAll(0x0007);                       // Switch on (main circuit relay)
  if (!waitAllForState(ST_SWITCHED_ON, 1000)) return false;
  writeControlwordAll(0x000F);                       // Enable operation (motors energised)
  if (!waitAllForState(ST_OP_ENABLED, 1000)) return false;

  Serial.println("All servos enabled (Profile Velocity mode)");
  return true;
}

// Enables the servos first if a non-zero speed is requested. Returns false if they would not enable.
bool setSpeeds(const int32_t rpm[NUM_DRIVES]) {
  bool anyMotion = false;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) anyMotion |= rpm[i] != 0;
  if (anyMotion && !allEnabled() && !servoEnableAll()) return false;
  applySpeeds(rpm);
  return true;
}
