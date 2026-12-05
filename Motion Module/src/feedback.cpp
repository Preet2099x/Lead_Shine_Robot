#include "feedback.h"
#include "var.h"

static bool           telemetryOn  = false;  // live printing starts OFF; type p to toggle (set true to print from boot)

bool toggleTelemetry() {
  telemetryOn = !telemetryOn;
  return telemetryOn;
}
static const uint32_t TELEMETRY_MS = 100;
static const uint32_t FEEDBACK_STALE_MS = 200;

bool feedbackValid(uint8_t i) {
  const Drive &d = drives[i];
  return d.havePos && d.posPerRev > 0 && millis() - d.lastFrameMs < FEEDBACK_STALE_MS;
}

double liveRpm(uint8_t i) {
  return (double)drives[i].sign * (double)drives[i].velCounts * 60.0 / (double)drives[i].countsPerRev;
}

double motorDegrees(uint8_t i) {
  return (double)drives[i].sign * (double)drives[i].totalCounts * 360.0 / (double)drives[i].posPerRev;
}

double wheelDegrees(uint8_t i) { return motorDegrees(i) / GEAR_RATIO; }

// Position change between the newest sample and the oldest one still inside RPM_FILTER_MS, over the real
// time between them. Averages out the speed hunting a belt / backlash causes; the time stamps are taken
// when each frame arrives, so a late SYNC cycle doesn't distort it.
double motorRpm(uint8_t i) {
  Drive &d = drives[i];
  if (d.histCount < 2 || d.posPerRev == 0) return 0.0;
  noInterrupts();
  uint8_t newest = (d.histHead + FB_HIST - 1) % FB_HIST;
  uint32_t tNew = d.histUs[newest];
  int64_t  pNew = d.histPos[newest];
  uint8_t  oldest = newest;
  for (uint8_t k = 1; k < d.histCount; k++) {
    uint8_t idx = (newest + FB_HIST - k) % FB_HIST;
    oldest = idx;
    if ((uint32_t)(tNew - d.histUs[idx]) >= RPM_FILTER_MS * 1000u) break;
  }
  uint32_t dtUs = tNew - d.histUs[oldest];
  int64_t  dPos = pNew - d.histPos[oldest];
  interrupts();
  if (dtUs == 0) return 0.0;
  return (double)d.sign * (double)dPos / (double)d.posPerRev * 60.0e6 / (double)dtUs;
}

double wheelRpm(uint8_t i) { return motorRpm(i) / GEAR_RATIO; }

void resetTravel() {
  for (Drive &d : drives) d.totalCounts = 0;
}

void telemetryTick() {
  static uint32_t last = 0;
  if (!telemetryOn || millis() - last < TELEMETRY_MS) return;
  last = millis();
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    char side = i == 0 ? 'L' : 'R';
    if (!feedbackValid(i)) { Serial.printf("%c: no feedback   ", side); continue; }
    double deg = wheelDegrees(i);
    double angle = fmod(deg, 360.0);
    if (angle < 0) angle += 360.0;
    Serial.printf("%c: motor %8.2f rpm (raw %8.2f) | wheel %7.2f rpm | wheel %11.3f deg (%8.3f rev, angle %7.3f) | motor %11.3f deg   ",
                  side, motorRpm(i), liveRpm(i), wheelRpm(i), deg, deg / 360.0, angle, motorDegrees(i));
  }
  Serial.println();
}
