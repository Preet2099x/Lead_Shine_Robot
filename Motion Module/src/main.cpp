/*
 * Motion Module - ROBOT build (I2C commands only, no CLI).
 * New robot: two Leadshine ELD2-CAN servo drives in Profile Velocity mode over CANopen. Teensy 4.0, FlexCAN_T4.
 *
 *   Upload:  pio run -e robot -t upload
 *   (src/main.cpp + tools/driveCLI.py is the bench build for driving from a terminal.)
 *
 * Commands: an ASCII number over I2C, slave address 0x72 (pins 18 SDA / 19 SCL), same as the old module.
 * The sender has to keep re-sending the current command, exactly like before.
 *
 *   0                    stop (S-curve ramp down)
 *   1 / 2                straight forward / backward            NORMAL_RPM, or BOOST_RPM with boost
 *   3 / 4                slow straight forward / backward
 *   11-20 / 21-30        turn in place (11-20 = left, 21-30 = right), 3 tiers: x1-x3 slow, x4-x6 mid, x7-x0 fast
 *   31-40 / 41-50        follow-me turns (same directions as 21-30 / 11-20), no boost
 *   111-120 / 121-130    forward arcs,  211-220 / 221-230 backward arcs, 3 tiers each
 *   172 / 174 / 272 / 274  d-pad aliases for 115 / 125 / 215 / 225
 *   61 / 71              normal speed -100 / +100 rpm, one step per press; saved in EEPROM, kept until changed
 *   68                   EMERGENCY ON: sudden stop (no S-curve, drives brake at their maximum rate),
 *                        EMERGENCY_PIN (15) HIGH, all motion ignored until 67
 *   67                   EMERGENCY OFF: EMERGENCY_PIN (15) LOW, commands work again
 *   62 / 72              wheel brake while held, one motor stops at once and the other keeps going:
 *                        straight 1-4 -> 62 stops the RIGHT motor, 72 the LEFT motor;
 *                        arcs 111-130 / 211-230 -> 62 stops the LEFT motor, 72 the RIGHT motor;
 *                        command 0 (stopping) -> 62 or 72 stops both motors at once (no S-curve);
 *                        62 + 72 together -> sudden stop, and the robot stays stopped (1 / 2 ignored) while
 *                        they are held. The next motion code releases a one-wheel brake and the stopped wheel
 *                        catches up on a very short S-curve (runs straight at once)
 *   65                   toggle boost: straight 1/2/3/4 and all arcs
 *   66                   toggle turbo turn: in-place turns 11-30
 *   101/102, 201/202, 301/302, 401/402   accepted and ignored (camera codes)
 *   anything else        stop (S-curve ramp down)
 *
 * Speeds (motor rpm):
 *   straight 1/2         500 normal, 1000 boost                  (NORMAL_RPM, BOOST_RPM)
 *   in-place turns       150 / 200 / 300 normal, 311 / 466 / 700 turbo   (TURBO_TURN_RPM = fast tier)
 *                        61 / 71 change normal turns by only TURN_SPEED_SCALE of the proportional amount
 *   Straight and turn codes are the old module's PWM table rescaled, so they keep their old left/right proportions:
 *   normal: PWM 200 -> NORMAL_RPM, boost: PWM 255 -> BOOST_RPM, turbo turn: PWM 180 -> TURBO_TURN_RPM.
 *
 * Arcs are different from the PWM robot: the drives hold each wheel at its exact speed, so the inner/outer
 * ratio IS the curve now (with PWM, a low inner PWM under load sagged and the arc came out tighter). The OUTER
 * wheel always keeps the straight speed (NORMAL_RPM, or BOOST_RPM with boost) and the INNER wheel is slowed to
 * a share of it (ARC_INNER_PCT_* in command.cpp = the old inner/outer ratios), e.g. at 500 rpm 117 = outer 500
 * / inner 165 rpm, a firm 1:3 arc. Above NORMAL_RPM arcs get gentler (ARC_SPEED_SCALE in config.h). Straight <-> arc therefore only changes the inner wheel; the outer one holds.
 * Speed changes (start, speed up, slow down, reverse, stop): the Teensy moves the commanded speed along a
 * jerk-limited S-curve (smooth jerk-in, constant acceleration, smooth jerk-out), a new target every
 * RAMP_TICK_MS. The time adapts to the change: gentler at high speed, and slowing down takes DECEL_TIME_RATIO
 * of the acceleration time. Stopping has its own jerk-limited curve with fixed braking limits (stop_curve.h,
 * STOP_* in config.h). Both wheels share one duration, so they arrive together and arcs stay on their
 * curve during the change. All settings are in config.h (see command.cpp for the curve).
 *
 * Stopping: 0, any non-motion code, or no command for COMMAND_TIMEOUT_MS -> S-curve to zero. With
 * KILL_ON_STOP the drives are disabled when it ends (6040h = 0x0000, torque cut). They re-enable by
 * themselves on the next motion command, which also takes over a curve in progress.
 *
 * Safety (all automatic, no CLI needed):
 *   - Drive watchdog: the Teensy sends a CANopen heartbeat every 100 ms and each drive is set up as its
 *     heartbeat consumer (1016h). If the Teensy hangs or the CAN cable comes off, the drives fault
 *     (Er903 heartbeat timeout) and stop on their own after DRIVE_WATCHDOG_MS.
 *   - Acknowledgment: every CYCLE_MS the Teensy sends SYNC and each drive answers with its statusword
 *     (TPDO1, 0x180 + node). A drive that misses MAX_MISSED answers in a row (or never came up) latches an
 *     EMERGENCY: EMERGENCY_PIN goes HIGH, both wheels get 0 and the drives are disabled; I2C commands are
 *     ignored. Once every drive answers again, all drives are restarted (NMT reset + full setup + enable,
 *     the same as a power-up), EMERGENCY_PIN goes LOW and commands work again. No reflash needed.
 *   - A faulted or disabled drive is fault-reset and re-enabled on the next motion command.
 *   - A drive that reboots (boot-up frame) is reconfigured.
 *   - Speeds are capped to the motor's max speed read from the drive (2711h).
 *
 * USB serial (115200) prints status / faults and also takes the same command codes (type a number + Enter).
 * A typed motion code is held until you type another one, 0 / s (stop), or close the terminal. See serial_cmd.cpp.
 * 'm' (no Enter needed) answers "<Teensy serial> | Motion Module", as the Power Module does.
 *
 * Wiring (one transceiver per bus, e.g. SN65HVD230 at 3.3V with Rs pin to GND):
 *   CAN1: Teensy pin 22 (CTX1) -> transceiver TXD, pin 23 (CRX1) -> transceiver RXD
 *   CAN2: Teensy pin 1  (CTX2) -> transceiver TXD, pin 0  (CRX2) -> transceiver RXD
 *   Transceiver CANH/CANL/GND -> drive CN5 pin 1 (CANH) / pin 3 (CANL) / pin 5 (GND)
 *   Each bus needs 120R at both ends (drive DIP SW6 = ON + 120R at the transceiver)
 *
 * "L" and "R" are the old module's motor channels: drive 0 of DRIVE_CFG is channel L (left motor, CAN1),
 * drive 1 is channel R (right motor, CAN2). If 1 drives backwards, flip both signs; if 11-20 turns the wrong
 * way, swap the two DRIVE_CFG entries; if only one wheel runs backwards, flip its sign.
 */

/*
 * Source layout (all in src/):
 *   config.h         user settings (pins, speeds, timings, safety)
 *   var.h / var.cpp  shared types, CANopen object indexes, global state
 *   can_bus          CAN transport, NMT, SYNC, heartbeat, SDO
 *   servo            DS402 state machine, speeds, ramps, enable
 *   drive_setup      drive bring-up, PDO / watchdog config, baud scan
 *   safety           acknowledgment monitoring and emergency latch
 *   command          command codes -> wheel speeds, stop ramps
 *   feedback         live rpm / degrees travelled
 *   i2c_cmd          I2C command input
 *   serial_cmd       USB serial command input (same codes, held until changed)
 *   debug_print      status line over USB serial (received codes, target / actual rpm, result); d toggles
 *   main.cpp         setup() / loop()
 */

#include <Arduino.h>
#include "config.h"
#include "var.h"
#include "can_bus.h"
#include "servo.h"
#include "drive_setup.h"
#include "safety.h"
#include "command.h"
#include "feedback.h"
#include "i2c_cmd.h"
#include "serial_cmd.h"
#include "debug_print.h"
// #include "homing.h"   // HOME FEATURE DISABLED for now - uncomment the lines marked "HOME" to bring it back

// Same number the old modules report (matches the Teensy's USB serial number)
static uint32_t getTeensySerial() {
  uint32_t num = HW_OCOTP_MAC0 & 0xFFFFFF;
  if (num < 10000000) num = num * 10;
  return num;
}

// Send 'm' on USB serial and the board says what it is
void printIdentity() {
  Serial.print(getTeensySerial());
  Serial.print(" | ");
  Serial.println("Motion Module");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 1000) {}
  loadNormalRpm();
  Serial.printf("Motion Module ROBOT build (I2C 0x%02X), %u drives, normal %ld / boost %ld / turbo turn %ld rpm\n",
                I2C_ADDRESS, NUM_DRIVES, (long)currentNormalRpm(), (long)BOOST_RPM, (long)TURBO_TURN_RPM);
  Serial.printf("Firmware built %s %s - emergency ON %d / OFF %d, EMR pin %u\n", __DATE__, __TIME__,
                EMERGENCY_ON_CODE, EMERGENCY_OFF_CODE, EMERGENCY_PIN);

  for (uint8_t i = 0; i < NUM_DRIVES; i++) {
    drives[i] = {};
    drives[i].id = DRIVE_CFG[i].id;
    drives[i].port = DRIVE_CFG[i].port;
    drives[i].countsPerRev = FALLBACK_PPR;
    drives[i].sign = DRIVE_CFG[i].sign;
  }

  pinMode(EMERGENCY_PIN, OUTPUT);
  digitalWrite(EMERGENCY_PIN, LOW);

  canInit();

  initDrives();
  if (!anyOnline() && scanBus()) initDrives();
  if (anyOnline()) servoEnableAll();  // hold position at zero speed

  i2cInit();
  Serial.println("Ready for I2C and serial commands");
  serialCmdInit();
}

void loop() {
  pollCan();         // also sends the heartbeat
  serialCmdTick();   // typed commands (USB serial)
  // homingTick();   // HOME (disabled): 'h' moves both wheels back to 0 rev / 0 deg
  handleI2c();       // before updateMotion(), so a command that arrived during a long wait isn't timed out
  if (emergency) {
    recoverTick();
  } else {
    maintainDrives();
    ackTick();
  }
  updateMotion();
  telemetryTick();
  debugTick();
}