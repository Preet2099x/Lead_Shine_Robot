#include "safety.h"
#include "can_bus.h"
#include "servo.h"
#include "drive_setup.h"

// ---------------- Acknowledgment / emergency ----------------

// EMERGENCY_PIN is HIGH while either emergency is on: the drive emergency (a drive stopped answering)
// or the manual one (command 68 = ON, 67 = OFF).
static bool manualOn = false;

static void writeEmergencyPin() { digitalWrite(EMERGENCY_PIN, (emergency || manualOn) ? HIGH : LOW); }

void setManualEmergency(bool on) {
  manualOn = on;
  writeEmergencyPin();
}
bool manualEmergency() { return manualOn; }

static void enterEmergency() {
  emergency = true;
  writeEmergencyPin();
  zeroAllTargets();
  writeControlwordAll(0x0000);
  Serial.println("EMERGENCY latched - drives stopped and disabled, waiting for them to answer again");
}

// Every CYCLE_MS: count drives that did not acknowledge the last SYNC, then send the next SYNC.
void ackTick() {
  static uint32_t last = 0;
  if (millis() - last < CYCLE_MS) return;
  last = millis();
  bool lost = false;
  for (Drive &d : drives) {
    d.missed = d.acked ? 0 : (d.missed < 255 ? d.missed + 1 : 255);
    d.acked = false;
    if (d.missed < MAX_MISSED) continue;
    Serial.printf("CAN%u node %u: no acknowledgment for %u cycles\n", d.port, d.id, MAX_MISSED);
    d.online = false;      // stop talking to it (no SDO timeouts, no heartbeat on a dead bus)
    d.configured = false;
    lost = true;
  }
  if (lost) {
    enterEmergency();
    return;
  }
  bool sent[3] = {false, false, false};
  for (Drive &d : drives) {
    if (!d.configured || sent[d.port]) continue;
    sendSync(d.port);
    sent[d.port] = true;
  }
}

// During an emergency: once every drive answers again, restart all of them like a power-up and clear it.
void recoverTick() {
  static uint32_t last = 0;
  if (millis() - last < RECOVER_POLL_MS) return;
  last = millis();
  bool all = true;
  for (Drive &d : drives) {  // ask every drive, so the debug line can show which one is silent
    int32_t sw;
    d.answering = sdoRead(d, OD_STATUSWORD, 0, sw, true);
    all &= d.answering;
  }
  if (!all) return;
  Serial.println("All drives answering again - restarting them");
  initDrives();
  for (Drive &d : drives)
    if (!d.online) return;
  if (!servoEnableAll()) return;
  emergency = false;
  writeEmergencyPin();
  Serial.println(manualOn ? "Drive emergency cleared - 68 emergency is still ON (send 68 to clear it)"
                          : "Emergency cleared - ready for commands");

}

