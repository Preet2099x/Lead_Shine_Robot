#include "debug_print.h"
#include <stdarg.h>
#include "var.h"
#include "command.h"
#include "feedback.h"
#include "safety.h"

static const uint32_t PRINT_MS      = 250;   // while commands arrive or a wheel is moving
static const uint32_t IDLE_PRINT_MS = 2000;  // nothing arriving, standing still
static const int      STOPPED_RPM   = 30;    // below this (motor rpm) a wheel counts as stopped

static bool debugOn = true;

// Codes received since the last line, in order. Written from the I2C interrupt and from loop().
static const uint8_t RX_SIZE = 128;
struct Rx { int code; bool fromSerial; };
static volatile Rx       rxBuf[RX_SIZE];
static volatile uint8_t  rxCount = 0;
static volatile uint16_t rxLost = 0;         // did not fit in rxBuf
static volatile uint16_t overwritten = 0;
static volatile uint16_t badCount = 0;
static volatile uint8_t  badBytes[4];
static volatile uint8_t  badLen = 0;

void debugRx(int code, bool fromSerial) {
  uint32_t primask;
  __asm__ volatile("mrs %0, primask" : "=r"(primask));
  __disable_irq();
  if (rxCount < RX_SIZE) {
    rxBuf[rxCount].code = code;
    rxBuf[rxCount].fromSerial = fromSerial;
    rxCount = rxCount + 1;
  } else {
    rxLost = rxLost + 1;
  }
  if (!primask) __enable_irq();
}

void debugBadI2c(const char *bytes, uint8_t n) {
  badLen = n < sizeof(badBytes) ? n : sizeof(badBytes);
  for (uint8_t i = 0; i < badLen; i++) badBytes[i] = (uint8_t)bytes[i];
  badCount = badCount + 1;
}

void debugI2cOverwritten() { overwritten = overwritten + 1; }

bool toggleDebugPrint() {
  debugOn = !debugOn;
  return debugOn;
}

// ---------------- Line building ----------------
static char   line[400];
static size_t len = 0;

static void add(const char *fmt, ...) {
  if (len >= sizeof(line) - 1) return;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(line + len, sizeof(line) - len, fmt, ap);
  va_end(ap);
  if (n > 0) len = min(len + (size_t)n, sizeof(line) - 1);
}

// "RX=I2C 1x3, 62x1, 1x4": the codes in the order they came, repeats counted
static void addRx(const Rx *rx, uint8_t n) {
  add("RX=");
  if (n == 0) { add("none"); return; }
  uint8_t groups = 0;
  for (uint8_t i = 0; i < n;) {
    uint8_t j = i + 1;
    while (j < n && rx[j].code == rx[i].code && rx[j].fromSerial == rx[i].fromSerial) j++;
    if (groups == 10) { add(", ..."); break; }
    add("%s%s %dx%u", groups ? ", " : "", rx[i].fromSerial ? "USB" : "I2C", rx[i].code, j - i);
    groups++;
    i = j;
  }
}

// What actually happened to the current command, judged from the measured wheel speeds
static void addResult(const CommandStatus &s, const int actual[NUM_DRIVES], bool haveFeedback) {
  add(" | Result=");
  if (emergency) { add("IGNORED (drive emergency: a drive stopped answering on CAN)"); return; }
  if (manualEmergency()) { add("IGNORED (emergency ON by %d, send %d)", EMERGENCY_ON_CODE, EMERGENCY_OFF_CODE); return; }
  if (s.cmd != 0 && !s.knownMotion) { add("%d is not a motion code -> stop", s.cmd); return; }
  if (!haveFeedback) { add("UNKNOWN (no feedback from a drive)"); return; }
  if (s.brakeCode != 0) {
    if (s.brakeMask == 0) { add("%d IGNORED (brake does nothing during this motion)", s.brakeCode); return; }
    uint8_t i = s.brakeMask == 0x1 ? 0 : 1;
    add("%d %s: %s wheel %s", s.brakeCode, abs(actual[i]) < STOPPED_RPM ? "DONE" : "BRAKING", i == 0 ? "LEFT" : "RIGHT",
        abs(actual[i]) < STOPPED_RPM ? "stopped" : "still turning");
    return;
  }
  bool wantStop = s.goal[0] == 0 && s.goal[1] == 0;
  if (s.cmd != 0 && wantStop) { add("NOT RUNNING (servos did not enable)"); return; }
  bool reached = true;
  for (uint8_t i = 0; i < NUM_DRIVES; i++)
    reached &= abs(actual[i] - (int)s.goal[i]) <= max(STOPPED_RPM, abs((int)s.goal[i]) / 10);
  if (reached) add(s.brakeLock ? "STOPPED (62 + 72 lock)" : wantStop ? "STOPPED" : "RUNNING OK");
  else if (s.ramping) add("RAMPING");
  else add("NOT FOLLOWING (actual differs from target)");
}

void debugTick() {
  static uint32_t last = 0;
  uint32_t since = millis() - last;
  if (since < PRINT_MS) return;

  CommandStatus s = commandStatus();
  int actual[NUM_DRIVES];
  bool haveFeedback = true, turning = false;
  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    bool ok = feedbackValid(i);
    haveFeedback &= ok;
    actual[i] = ok ? (int)lround(liveRpm(i)) : 0;
    turning |= abs(actual[i]) >= STOPPED_RPM;
  }
  if (rxCount == 0 && badCount == 0 && s.cmd == 0 && !s.ramping && !turning && since < IDLE_PRINT_MS) return;
  last = millis();

  static Rx rx[RX_SIZE];
  uint8_t bytes[sizeof(badBytes)];
  noInterrupts();
  uint8_t n = rxCount;
  for (uint8_t i = 0; i < n; i++) { rx[i].code = rxBuf[i].code; rx[i].fromSerial = rxBuf[i].fromSerial; }
  uint16_t lost = rxLost, over = overwritten, bad = badCount;
  uint8_t nBytes = badLen;
  for (uint8_t i = 0; i < nBytes; i++) bytes[i] = badBytes[i];
  rxCount = 0;
  rxLost = overwritten = badCount = 0;
  interrupts();

  if (!debugOn || !Serial) return;  // codes are still drained, so turning it back on starts fresh

  len = 0;
  addRx(rx, n);
  if (lost) add(" (+%u more)", lost);
  if (over) add(" | Overwritten=%u", over);
  if (bad) {
    add(" | BadI2C=%u bytes", bad);
    for (uint8_t i = 0; i < nBytes; i++) add(" %02X", bytes[i]);
  }
  add(" | Cmd=%d | Brake=", s.cmd);
  if (s.brakeLock) add("LOCK");
  else if (s.brakeCode == 0) add("off");
  else add("%d->%s", s.brakeCode, s.brakeMask == 0x1 ? "LEFT" : s.brakeMask == 0x2 ? "RIGHT" : "none");
  add(" | Target L=%ld R=%ld", (long)s.goal[0], (long)s.goal[1]);
  add(" | Sent L=%ld R=%ld", (long)s.now[0], (long)s.now[1]);
  if (haveFeedback) add(" | Actual L=%d R=%d", actual[0], actual[1]);
  else add(" | Actual=no feedback");
  add(" | Normal=%ld Boost=%d Turbo=%d", (long)currentNormalRpm(), s.straightBoost, s.turnBoost);
  addResult(s, actual, haveFeedback);
  if (emergency)
    for (uint8_t i = 0; i < NUM_DRIVES; i++)
      add(" | %s CAN%u node %u: %s", i == 0 ? "LEFT" : "RIGHT", drives[i].port, drives[i].id,
          drives[i].answering ? "answering" : "NO ANSWER");
  Serial.println(line);
}
