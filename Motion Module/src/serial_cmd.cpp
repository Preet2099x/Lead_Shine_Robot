#include "serial_cmd.h"
#include "var.h"
#include "command.h"
#include "feedback.h"
#include "debug_print.h"
// #include "homing.h"   // HOME FEATURE DISABLED for now - uncomment the lines marked "HOME" to bring it back

// Typed motion codes are HELD: the code is re-sent every KEEPALIVE_MS so the robot keeps moving past
// COMMAND_TIMEOUT_MS, until you type another code, 0 / s (stop), or the terminal disconnects.
// Toggles / speed steps (61, 65, 66, 71) are sent once, not repeated.
static const uint32_t KEEPALIVE_MS = 100;

static int      heldMotion = 0;   // 0 = nothing held
static uint32_t lastKeep = 0;

static void printHelp() {
  Serial.println("Serial commands (type, then Enter):");
  Serial.println("  <number>  motion code, held until you change it (e.g. 1 fwd, 2 back, 3/4 slow, 11-20 turn L, 21-30 turn R,");
  Serial.println("            111-130 / 211-230 arcs, 61 / 71 speed -/+ (saved), 65 boost, 66 turbo turn)");
  Serial.println("  0 or s    stop (S-curve)");
  Serial.printf("  %d        EMERGENCY ON : sudden stop, pin %u HIGH, motion ignored until %d\n", EMERGENCY_ON_CODE,
                EMERGENCY_PIN, EMERGENCY_OFF_CODE);
  Serial.printf("  %d        EMERGENCY OFF: pin %u LOW, commands work again\n", EMERGENCY_OFF_CODE, EMERGENCY_PIN);
  Serial.println("  62 / 72   brake one motor (held until the next motion code):");
  Serial.println("            straight 1-4 -> 62 stops RIGHT, 72 stops LEFT;  arc -> 62 stops LEFT, 72 stops RIGHT");
  Serial.println("            after 0 / s (stopping) -> 62 or 72 stops both motors at once");
  Serial.println("  b         62 + 72 together (both brakes) -> sudden stop, stays stopped until the next motion code");
  Serial.println("  z         zero the degrees-travelled counters         ?  this help");
  Serial.println("  m         print the Teensy serial number and module name (no Enter needed)");
  // HOME: Serial.println("  h         TEST: home - both wheels run back at 300 rpm to 0 revolutions and 0 degrees (s or any motion code aborts)");
  Serial.println("  p         start / stop the live rpm + degrees printout (off at boot)");
  Serial.println("  d         stop / start the debug status line: received codes, target / actual rpm, result (on at boot)");
}

static void stopHeld() {
  // homingAbort();   // HOME
  heldMotion = 0;
  stopCommand();   // a typed 0 / s always stops at once (not filtered like I2C zeros)
}

static void handleLine(const char *line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if ((*line >= '0' && *line <= '9') || *line == '-') {
    int v = atoi(line);
    debugRx(v, true);
    if (v == 0) { stopHeld(); Serial.println("serial: stop"); return; }
    if (v == EMERGENCY_ON_CODE) { heldMotion = 0; setCommand(v); return; }   // emergency ON, never held
    if (v == EMERGENCY_OFF_CODE) { setCommand(v); return; }                  // emergency OFF, never held
    if (v == 61 || v == 65 || v == 66 || v == 71) {   // one-shot: don't change what is held
      setCommand(v);
      return;
    }
    heldMotion = v;
    lastKeep = millis();
    setCommand(v);
    Serial.printf("serial: command %d (held, 0 or s to stop)\n", v);
    return;
  }
  switch (*line) {
    case 's': case 'S': case 'x': case 'X': stopHeld(); Serial.println("serial: stop"); break;
    case 'z': case 'Z': resetTravel(); Serial.println("serial: travel counters zeroed"); break;
    case 'b': case 'B':   // both brake codes at the same moment, as a sender does with both buttons held
      heldMotion = 0;
      debugRx(BRAKE_CODE_A, true);
      debugRx(BRAKE_CODE_B, true);
      setCommand(BRAKE_CODE_A);
      setCommand(BRAKE_CODE_B);
      Serial.println("serial: 62 + 72 (both brakes)");
      break;
    case 'p': case 'P':
      Serial.println(toggleTelemetry() ? "serial: live print ON (p to stop)" : "serial: live print OFF (p to start)");
      break;
    case 'd': case 'D':
      Serial.println(toggleDebugPrint() ? "serial: debug status ON (d to stop)" : "serial: debug status OFF (d to start)");
      break;
    // case 'h': case 'H': heldMotion = 0; homingStart(true); break;   // HOME   // TEST: home = back to 0 revolutions and 0 degrees
    case '?':           printHelp(); break;
    default: Serial.printf("serial: unknown '%s' - ? for help\n", line); break;
  }
}

void serialCmdInit() { printHelp(); }

void serialCmdTick() {
  static char buf[24];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'm') {  // identify: acts at once, the host may send it without Enter
      n = 0;
      printIdentity();
    } else if (c == '\n' || c == '\r') {
      buf[n] = '\0';
      n = 0;
      handleLine(buf);
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }

  // Safety: drop the held motion if the terminal is closed or an emergency latched
  if (heldMotion != 0 && (!Serial || emergency)) {
    heldMotion = 0;
    stopCommand();
    return;
  }
  if (heldMotion != 0 && millis() - lastKeep >= KEEPALIVE_MS) {
    lastKeep = millis();
    debugRx(heldMotion, true);
    setCommand(heldMotion);
  }
}
