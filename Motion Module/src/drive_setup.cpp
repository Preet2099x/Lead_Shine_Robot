#include "drive_setup.h"
#include "can_bus.h"
#include "servo.h"

// ---------------- Drive setup ----------------

static void readCountsPerRev(Drive &d) {
  int32_t v;
  if (sdoRead(d, OD_PR0_08, 0, v) && v > 0) {
    d.countsPerRev = (uint32_t)v;
  } else if (sdoRead(d, OD_FEED_CONSTANT, 1, v) && v > 0) {
    d.countsPerRev = (uint32_t)v;
  } else {
    d.countsPerRev = FALLBACK_PPR;
    Serial.printf("CAN%u node %u: could not read counts/rev, assuming %lu\n", d.port, d.id, (unsigned long)d.countsPerRev);
  }
}

static void updateMotorMaxRpm() {
  motorMaxRpm = 0;
  for (Drive &d : drives)
    if (d.online && d.maxRpm > 0) motorMaxRpm = motorMaxRpm ? min(motorMaxRpm, d.maxRpm) : d.maxRpm;
}

// RPDO1 = 60FFh target velocity (int32). Must be done in NMT pre-operational.
static void configureRpdo1(Drive &d) {
  const uint32_t cobId = 0x200u + d.id;
  d.rpdoType = 0;
  if (!sdoWrite(d, OD_RPDO1_COMM, 1, 0x80000000u | cobId, 4)) return;  // disable PDO while editing
  sdoWrite(d, OD_RPDO1_MAP, 0, 0, 1);
  if (!sdoWrite(d, OD_RPDO1_MAP, 1, ((uint32_t)OD_TARGET_VEL << 16) | 0x20, 4)) return;
  if (!sdoWrite(d, OD_RPDO1_MAP, 0, 1, 1)) return;

  if (sdoWrite(d, OD_RPDO1_COMM, 2, 1, 1)) {
    d.rpdoType = 1;
  } else if (sdoWrite(d, OD_RPDO1_COMM, 2, 255, 1)) {
    d.rpdoType = 255;
    Serial.printf("CAN%u node %u: synchronous RPDO refused, using asynchronous RPDO\n", d.port, d.id);
  } else {
    return;
  }
  if (!sdoWrite(d, OD_RPDO1_COMM, 1, cobId, 4)) d.rpdoType = 0;
}

// TPDO1 = position (32 bit) + actual velocity 606Ch (32 bit) = 8 bytes, sent by the drive after every SYNC.
// The frame itself is also the acknowledgment each cycle. Position is the raw encoder count (6063h) for the
// finest resolution; if that can't be mapped (or 608Fh is unreadable) 6064h (command units) is used instead.
static bool configureTpdo1(Drive &d) {
  const uint32_t cobId = 0x180u + d.id;
  if (!sdoWrite(d, OD_TPDO1_COMM, 1, 0x80000000u | cobId, 4)) return false;  // disable PDO while editing
  sdoWrite(d, OD_TPDO1_MAP, 0, 0, 1);

  bool mapped = false;
  if (d.encRes > 0 && sdoWrite(d, OD_TPDO1_MAP, 1, ((uint32_t)OD_POSITION_INTERNAL << 16) | 0x20, 4)) {
    d.posIndex = OD_POSITION_INTERNAL;
    d.posPerRev = d.encRes;
    mapped = true;
  } else if (sdoWrite(d, OD_TPDO1_MAP, 1, ((uint32_t)OD_POSITION_ACTUAL << 16) | 0x20, 4)) {
    d.posIndex = OD_POSITION_ACTUAL;
    d.posPerRev = d.countsPerRev;
    mapped = true;
  }
  if (!mapped) return false;

  return sdoWrite(d, OD_TPDO1_MAP, 2, ((uint32_t)OD_VELOCITY_ACTUAL << 16) | 0x20, 4) &&
         sdoWrite(d, OD_TPDO1_MAP, 0, 2, 1) &&
         sdoWrite(d, OD_TPDO1_COMM, 2, 1, 1) &&                    // send after every SYNC
         sdoWrite(d, OD_TPDO1_COMM, 1, cobId, 4);
}

// Brings one drive from power-up (or reboot) to ready: everything that is lost when a drive restarts.
static bool setupDrive(Drive &d) {
  d.configured = false;
  d.needsSetup = false;
  sendNmt(d.port, NMT_PRE_OP, d.id);
  int32_t dummy;
  d.online = sdoRead(d, OD_STATUSWORD, 0, dummy, d.reportedOffline);
  if (!d.online) {
    if (!d.reportedOffline)
      Serial.printf("CAN%u node %u: not answering (%s) - check power, node ID, baud rate, wiring. Retrying every %lu s\n",
                    d.port, d.id, canPins(d.port), (unsigned long)(OFFLINE_RETRY_MS / 1000));
    d.reportedOffline = true;
    updateMotorMaxRpm();
    return false;
  }
  d.reportedOffline = false;

  readCountsPerRev(d);
  int32_t encRes = 0;
  d.encRes = (sdoRead(d, OD_ENCODER_RES, 1, encRes) && encRes > 0) ? (uint32_t)encRes : 0;
  d.histCount = 0;    // drop the rpm history across a (re)configure
  d.havePos = false;  // re-baseline: an incremental encoder restarts at 0 after a drive reboot; totalCounts is kept
  int32_t ratedRpm = 0, maxRpm = 0;
  sdoRead(d, OD_MOTOR_RATED_RPM, 0, ratedRpm);
  sdoRead(d, OD_MOTOR_MAX_RPM, 0, maxRpm);
  d.maxRpm = (maxRpm >= 100 && maxRpm <= 20000) ? maxRpm : 0;  // ignore values that don't look like rpm
  Serial.printf("CAN%u node %u: online, %lu counts/rev, motor rated %ld rpm, max %ld rpm\n", d.port, d.id,
                (unsigned long)d.countsPerRev, (long)ratedRpm, (long)maxRpm);

  d.accelCounts = d.decelCounts = 0;
  setRamp(d, RAMP_RPM_PER_S);
  sdoWrite(d, OD_MODE_OF_OP, 0, MODE_PROFILE_VELOCITY, 1);
  configureRpdo1(d);
  if (d.rpdoType == 0) Serial.printf("CAN%u node %u: RPDO setup failed, using SDO (not simultaneous)\n", d.port, d.id);
  if (!configureTpdo1(d))
    Serial.printf("CAN%u node %u: TPDO1 setup failed - no acknowledgment, emergency will trip\n", d.port, d.id);
  else
    Serial.printf("CAN%u node %u: feedback via %04Xh, %lu counts/rev (%.5f deg/count)\n", d.port, d.id, d.posIndex,
                  (unsigned long)d.posPerRev, 360.0 / (double)d.posPerRev);

  if (DRIVE_WATCHDOG) {
    if (sdoWrite(d, OD_HEARTBEAT_CONSUMER, 1, ((uint32_t)MASTER_NODE_ID << 16) | DRIVE_WATCHDOG_MS, 4))
      Serial.printf("CAN%u node %u: watchdog on - stops itself if the Teensy is silent for %u ms\n",
                    d.port, d.id, DRIVE_WATCHDOG_MS);
    else
      Serial.printf("CAN%u node %u: watchdog not accepted (1016h) - drive will NOT stop on its own\n", d.port, d.id);
  }

  sendNmt(d.port, NMT_START, d.id);  // PDOs only work in NMT operational
  d.targetRpm = 0;
  d.acked = false;
  d.missed = 0;
  d.configured = true;
  updateMotorMaxRpm();
  return true;
}

void initDrives() {
  // Reset every drive on its own bus and wait for the boot-up messages
  for (Drive &d : drives) {
    d.configured = false;
    d.bootupSeen = false;
    d.online = false;
    sendNmt(d.port, NMT_RESET, d.id);
  }
  uint32_t start = millis();
  bool allBooted = false;
  while (!allBooted && millis() - start < 3000) {
    pollCan();
    allBooted = true;
    for (Drive &d : drives) allBooted &= d.bootupSeen;
  }
  delay(100);
  for (Drive &d : drives) setupDrive(d);
}

// Tries every baud rate the ELD2-CAN supports, adopts the first one where a drive boots up.
bool scanBus() {
  static const uint32_t bauds[] = {1000000, 800000, 500000, 250000, 125000};
  Serial.println("No drive answered - scanning baud rates on CAN1 and CAN2...");
  for (uint32_t baud : bauds) {
    canSetBaud(baud);
    delay(20);
    pollCan();
    sendNmt(1, NMT_RESET, 0x00);
    sendNmt(2, NMT_RESET, 0x00);
    uint32_t start = millis();
    CAN_message_t m;
    while (millis() - start < 2500) {
      for (uint8_t port = 1; port <= 2; port++) {
        if (canRead(port, m) && m.id > 0x700 && m.id <= 0x77F) {
          canBaud = baud;
          Serial.printf("  node %lu answered on CAN%u at %lu bit/s\n", (unsigned long)(m.id - 0x700), port,
                        (unsigned long)baud);
          delay(500);  // let the other drive boot too
          return true;
        }
      }
    }
  }
  canSetBaud(canBaud);
  Serial.println("  no drive found at any baud rate - check transceivers and wiring");
  return false;
}

// Reconfigures drives that rebooted and retries drives that are missing.
void maintainDrives() {
  static uint32_t lastRetry = 0;
  for (Drive &d : drives) {
    if (!d.needsSetup) continue;
    Serial.printf("CAN%u node %u: drive rebooted - reconfiguring\n", d.port, d.id);
    delay(100);
    setupDrive(d);
  }
  if (millis() - lastRetry < OFFLINE_RETRY_MS) return;
  lastRetry = millis();
  for (Drive &d : drives)
    if (!d.online && setupDrive(d)) Serial.printf("CAN%u node %u: drive found\n", d.port, d.id);
}
