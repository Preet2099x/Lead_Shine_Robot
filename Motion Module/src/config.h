#pragma once
// User configuration: wiring, speeds, timings, safety. Edit here.
#include <Arduino.h>

// ---------------- User configuration ----------------
struct DriveConfig { uint8_t port; uint8_t id; int8_t sign; };   // port: 1 = CAN1 (pins 22/23), 2 = CAN2 (pins 1/0)
static const DriveConfig DRIVE_CFG[]   = {{1, 16, -1},      // channel L = LEFT motor:  drive on CAN1, node ID 16
                                          {2, 16, +1}};     // channel R = RIGHT motor: drive on CAN2, node ID 16 (mirrored mount, belt)
// sign: chosen so a positive speed drives the robot FORWARD (command 1). Both signs were flipped (+1/-1 ->
// -1/+1) to reverse forward / backward; the turn and arc rows in command.cpp were swapped back to match.
// If 1 ever drives backwards: flip BOTH signs. If then 11-20 turns the wrong way: swap the two entries.
static const uint32_t CAN_BAUD_DEFAULT = 1000000;   // must match the drives (scanned at boot if nothing answers)
static const uint8_t  I2C_ADDRESS      = 0x72;

static const int32_t  NORMAL_RPM       = 500;       // normal speed at power-up: straight 1/2; also scales normal turns and arcs
static const int32_t  RPM_STEP         = 100;       // 61 lowers / 71 raises the normal speed by this much
static const int32_t  MIN_NORMAL_RPM   = 100;
static const int32_t  MAX_NORMAL_RPM   = 2000;      // the motor's own max (2711h) still caps the wheels
static const float    TURN_SPEED_SCALE = 0.3;       // how much of a 61 / 71 change in-place turns 11-30 follow
                                                    // (1.0 = same proportion as straight 1/2, 0 = turns never change)
static const float    ARC_SPEED_SCALE  = 0.5;       // above NORMAL_RPM, how much of the extra speed adds to the wheel
                                                    // difference in arcs 111-130 / 211-230 (1.0 = same shape
                                                    // at every speed, 0 = turn rate stops rising)
static const int32_t  SHARP_ARC_MAX_RPM = 1500;     // fastest outer wheel in the sharp arcs (117-120, 127-130, 217-220,
                                                    // 227-230); gentler arcs keep the full speed
static const int32_t  BOOST_RPM        = 1000;     // straight 1/2 with boost (65); also scales boosted arcs
static const int32_t  TURBO_TURN_RPM   = 700;       // fastest in-place turn with turbo turn (66)

// ---- Speed changes (start, speed up, slow down, stop, reverse) ----
// Every change follows one jerk-limited S-curve: a smooth jerk-in, a constant-acceleration middle, a smooth
// jerk-out (sine-shaped, so acceleration AND jerk are continuous - no kick at either end).
// Time for a change = speed change / average rate. Acceleration rate depends on speed (gentler when fast):
//   full ACCEL_RPM_PER_S up to TAPER_LOW_RPM, falling linearly to ACCEL_HIGH_RPM_PER_S at TAPER_HIGH_RPM.
// Speed-ups to high speed take HIGH_ACCEL_TIME_SCALE longer, and inside such a speed-up the acceleration
// eases off as the speed rises (firm at low speed, gentle near the top - no hard arrival at high speed).
// Slowing down to a lower speed takes DECEL_TIME_RATIO x the plain acceleration time (not scaled).
// Stopping (to 0) has its own curve, see STOP_* below.
// Starting from standstill is the exception: it always takes START_RAMP_MS, whatever the target speed.
static const float    ACCEL_RPM_PER_S      = 1500;  // average acceleration (speed change / time) at low speed
static const float    ACCEL_HIGH_RPM_PER_S = 700;   // ...at TAPER_HIGH_RPM and above
static const float    TAPER_LOW_RPM        = 700;   // full rate up to this speed
static const float    TAPER_HIGH_RPM       = 1500;  // ACCEL_HIGH_RPM_PER_S from this speed up
static const float    HIGH_ACCEL_TIME_SCALE = 1.2;  // speed-ups to high speed take this much longer (1.2 = +20%);
static const float    HIGH_ACCEL_FULL_RPM  = 1000;  // ...fully from this speed, blended in from TAPER_LOW_RPM. 1.0 = off
static const float    DECEL_TIME_RATIO     = 0.75;  // deceleration time / acceleration time (0.75 = slowing is a quarter quicker)
static const float    CURVE_JERK_FRACTION  = 0.25;  // share of the curve spent in EACH jerk phase (0.05..0.5).
                                                    // Higher = softer start/end but higher peak; 0.5 = no constant part.
                                                    // Peak acceleration = average / (1 - this): 0.25 -> 1.33 x average.
// ---- Stopping (0, a non-motion code, command timeout, and the stop phase of a reversal) ----
// Jerk-limited stop with fixed braking limits (stop_curve.h), so it fits any speed: braking builds up over
// STOP_JERK_MS, holds at STOP_DECEL_RPM_PER_S, then eases off at the same jerk (soft landing). Motor rpm,
// measured on the faster wheel; the other wheel stays in proportion, so an arc stops along its path.
// Stop times with the defaults: 200 rpm 0.36 s, 500 rpm 0.6 s, 1000 rpm 0.87 s, 2000 rpm 1.4 s,
// 3000 rpm 2.0 s.
static const float    STOP_DECEL_RPM_PER_S = 1800;  // strongest braking. Higher = shorter stop at high speed
static const float    STOP_JERK_MS         = 300;   // time to build up to that. Higher = softer (and longer) stop
static const float    STOP_TAIL_MS         = 40;    // very end of the landing: higher = gentler, longer last bit
static const float    STOP_END_RPM         = 10;    // below this the wheel is set to 0

// ---- S-curve stop, ONLY when stopping (or reversing) out of commands 1 / 2, straight fwd / back ----
// Used instead of the stop curve above: one S-curve from the current speed to 0 in a fixed time, from any speed.
// Speed left at 0 / 25 / 50 / 75 / 100 % of the time: 100 / 83 / 50 / 17 / 0 % (with CURVE_JERK_FRACTION 0.25).
static const bool     SCURVE_STOP          = true;  // false = 1 / 2 use the stop curve above too
static const uint32_t SCURVE_STOP_MS       = 1000;
// Command 1 only: CMD1_STOP_MS, longer above CMD1_STOP_FROM_RPM: 2000 rpm -> 1.0 s + 1000 x 0.4 = 1.4 s.
static const uint32_t CMD1_STOP_MS               = 1000;
static const float    CMD1_STOP_FROM_RPM         = 1000;
static const float    CMD1_STOP_EXTRA_MS_PER_RPM = 0.4;
static const uint32_t STOP_HOLD_MS         = 200;   // 1 / 2: keep torque on this long after reaching 0

// Steering while moving: the speed DIFFERENCE between the wheels ((L - R) / 2) changes at this average rate,
// separately from the forward speed. High = the robot stops / starts curving almost at once when you
// switch between arcs and turns (no leftover arcing). Example: arc 111 (L 360 / R 500) -> arc 121 (L 500 / R 360):
// the difference swaps sides in 70 ms while the forward speed (430) stays.
// Starting from rest, stopping, and any change where one wheel keeps its speed (straight <-> arc: the outer
// wheel holds NORMAL / BOOST rpm, only the inner wheel changes) keep both wheels in proportion instead.
static const float    STEER_RPM_PER_S      = 2000;  // lower = softer steering changes, but more leftover arcing
static const uint32_t STEER_MIN_MS         = 60;    // shortest steering change
static const uint32_t START_RAMP_MS        = 2000;  // every start from standstill takes exactly this, whatever the
                                                    // target speed (straight, turns, arcs, after a reversal)
static const uint32_t CMD2_START_RAMP_MS   = 2700;  // command 2 starts from standstill more gently than START_RAMP_MS
static const float    CMD1_ACCEL_SCALE     = 1.5;   // command 1 speeds up this much faster (1.5 = +50% acceleration)
// Driving / arc -> turn 11-30: time = forward speed / this rate, but at least TURN_ENTRY_MIN_MS.
static const float    TURN_ENTRY_RPM_PER_S = 1300;  // average slow-down rate, LOWER = smoother
static const uint32_t TURN_ENTRY_MIN_MS    = 500;
static const float    TURN_ENTRY_BACK_RPM_PER_S = 2200;  // the same two settings when driving BACKWARD
static const uint32_t TURN_ENTRY_BACK_MIN_MS    = 300;
// Turns 11-30 from standstill when the speed is above the default (or turbo turn): start at TURN_STEP_START_RPM,
// then add TURN_STEP_RPM every TURN_STEP_MS until the selected turn speed is reached.
static const int32_t  TURN_STEP_START_RPM  = 150;
static const int32_t  TURN_STEP_RPM        = 30;
static const uint32_t TURN_STEP_MS         = 100;
static const uint32_t RAMP_MIN_MS          = 80;    // shortest speed change
static const uint32_t RAMP_MAX_MS          = 2000;  // longest speed change: any speed is reached within this.
                                                    // Changes that would take longer are squeezed into it, so they
                                                    // accelerate HARDER (0 -> 3000 rpm: about 2.5x the rate above)
static const uint32_t RAMP_TICK_MS         = 10;    // new target this often along the curve
static const float    DRIVE_RAMP_MARGIN    = 1.5;   // the drive's own ramp (6083h/6084h) = curve peak x this, so it
                                                    // smooths the 10 ms steps into straight lines instead of jumping
static const uint32_t RAMP_RPM_PER_S   = 1000;      // plain drive-side ramp, only used at drive setup and after the home move
static const uint32_t HARD_STOP_RPM_PER_S = 60000;  // drive-side ramp for aborts (home abort): the drive's factory 6084h
static const uint32_t COMMAND_TIMEOUT_MS = 150;     // no command for this long -> stop (old module: 1000 ms). The sender must re-send faster than this:
                                                    // if the robot stutters while a button is held, raise it.
static const bool     KILL_ON_STOP     = true;      // when the stop ramp reaches 0, also disable the drives (6040h = 0x0000): torque is cut.
                                                    // They re-enable by themselves on the next motion command.
static const uint32_t REFRESH_MS       = 250;       // re-send the current targets this often while moving

static const bool     DRIVE_WATCHDOG   = true;      // drives stop themselves if the Teensy goes silent (1016h)
static const uint8_t  MASTER_NODE_ID   = 0x7F;      // heartbeat COB-ID 0x77F; must not clash with a drive ID
static const uint16_t HEARTBEAT_MS     = 100;
static const uint16_t DRIVE_WATCHDOG_MS = 500;      // drive faults (Er903) after this long without a heartbeat

static const uint8_t  EMERGENCY_PIN    = 15;        // EMR output. HIGH = emergency (68 received, or a drive stopped answering), LOW = clear (67)
static const uint32_t CYCLE_MS         = 20;        // SYNC / acknowledgment cycle
// OPTIONAL stray-zero filter (for noise / delays on the I2C link): while moving, up to ZERO_IGNORE_COUNT
// zeros in a row are ignored and the current motion continues; the next zero stops. Any other code resets
// the count. Set ZERO_FILTER = false to stop on the first 0 again. Serial "0" / "s" always stop at once.
// Note: a real stop then comes (ZERO_IGNORE_COUNT + 1) sender periods later (e.g. 11 x 20 ms = 220 ms).
static const bool     ZERO_FILTER      = false;
static const uint8_t  ZERO_IGNORE_COUNT = 10;
// Emergency ON / OFF (repeats of the same code change nothing, so the controller may send it many times):
//   68 = ON : sudden stop (no S-curve, drives brake at HARD_STOP_RPM_PER_S), EMERGENCY_PIN HIGH,
//             every motion code is ignored (the robot cannot move) until 67
//   67 = OFF: EMERGENCY_PIN LOW (unless a drive emergency is latched), commands work again
static const int      EMERGENCY_ON_CODE  = 68;
static const int      EMERGENCY_OFF_CODE = 67;
static const uint32_t SUDDEN_STOP_KILL_MS = 200;    // with KILL_ON_STOP: cut torque this long after a sudden stop (motors brake first)
// Wheel brake, active while the code keeps arriving (the sender repeats it while the button is held).
// It stops ONE motor at once (no S-curve, drive brakes at HARD_STOP_RPM_PER_S); the other motor keeps its
// speed, so the robot pivots around the stopped wheel:
//                                     62             72
//   straight 1-4                      RIGHT motor    LEFT motor
//   arcs 111-130 / 211-230 (+ d-pad)  LEFT motor     RIGHT motor
//   command 0 (stopping on the S-curve)  62 or 72 -> SUDDEN STOP of both motors at once (no S-curve)
//   in-place turns 11-50: ignored, the turn continues
//   62 AND 72 pressed together (any motion): SUDDEN STOP of both motors (no S-curve). The robot stays
//                                stopped - 1 / 2 / any motion code is ignored - while 62 or 72 is still
//                                arriving, and accepts commands again BRAKE_LOCK_RELEASE_MS after both are let go
// LEFT = DRIVE_CFG[0] (CAN1), RIGHT = DRIVE_CFG[1] (CAN2). Which motor stops: 'L' or 'R' below.
// Release: the next motion code (e.g. 1 again). The stopped wheel catches up with the other one on a very
// short S-curve (BRAKE_RELEASE_RPM_PER_S), so the robot runs straight again almost at once.
static const int      BRAKE_CODE_A     = 62;
static const char     BRAKE_A_STRAIGHT = 'R';      // motor 62 stops during straight 1-4
static const char     BRAKE_A_ARC      = 'L';      // motor 62 stops during an arc
static const int      BRAKE_CODE_B     = 72;
static const char     BRAKE_B_STRAIGHT = 'L';      // motor 72 stops during straight 1-4
static const char     BRAKE_B_ARC      = 'R';      // motor 72 stops during an arc
static const uint32_t BRAKE_BOTH_MS    = 100;      // 62 and 72 arriving within this time of each other = both pressed.
                                                   // Must be longer than the sender's repeat period.
static const uint32_t BRAKE_LOCK_RELEASE_MS = 200; // after 62 + 72: no 62 / 72 for this long = let go, robot may move again
static const float    BRAKE_RELEASE_RPM_PER_S = 5000;  // stopped wheel back to speed at this average rate:
                                                   // 500 rpm in 0.1 s, 1000 rpm in 0.2 s (higher = faster, harder)
static const uint32_t BRAKE_RELEASE_MIN_MS    = 60;    // shortest brake release
static const uint8_t  MAX_MISSED       = 10;        // missed acknowledgments in a row -> emergency (10 x 20 ms = 200 ms)
static const uint32_t RECOVER_POLL_MS  = 500;       // during emergency, check this often whether the drives answer again

static const uint32_t FALLBACK_PPR     = 10000;     // command units per rev if it can't be read
static const uint32_t OFFLINE_RETRY_MS = 2000;

static const double   GEAR_RATIO       = 6.0;       // motor turns per wheel-shaft turn (1:6 reduction). Wheel degrees = motor degrees / this
static const uint32_t RPM_FILTER_MS    = 600;      // smoothed rpm = position change over this window (longer = smoother, slower to react)
// ----------------------------------------------------

static const uint8_t NUM_DRIVES = sizeof(DRIVE_CFG) / sizeof(DRIVE_CFG[0]);
static_assert(NUM_DRIVES == 2, "motion tables are written for exactly two drives (L, R)");
