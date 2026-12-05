#pragma once
// Shared types, CANopen object indexes and global state.
#include <Arduino.h>
#include "config.h"

static const uint8_t FB_HIST = 128;  // position samples kept per drive for the smoothed rpm (128 x 20 ms = 2.5 s max window)

struct Drive {
  uint8_t  id;
  uint8_t  port;
  uint32_t countsPerRev;
  int32_t  targetRpm;
  int32_t  maxRpm;        // motor max speed read from 2711h, 0 = unknown
  uint32_t accelCounts;   // last 6083h / 6084h written (0 = unknown, write next time)
  uint32_t decelCounts;
  bool     online;
  bool     configured;    // setupDrive() finished; a boot-up frame after this means the drive rebooted
  bool     needsSetup;
  bool     bootupSeen;
  bool     reportedOffline;
  bool     answering;     // during a drive emergency: replied to the last recovery poll
  uint8_t  rpdoType;      // 1 = synchronous, 255 = asynchronous, 0 = RPDO not configured (SDO fallback)
  bool     acked;         // TPDO1 (statusword) received since the last cycle
  uint8_t  missed;        // cycles in a row without an acknowledgment
  int8_t   sign;          // copy of DRIVE_CFG sign: positive = robot forward
  // Live feedback from TPDO1 (position + velocity, sent by the drive after every SYNC)
  uint32_t encRes;        // encoder counts per motor rev (608Fh-01), 0 = unknown
  uint16_t posIndex;      // object mapped as position: 0x6063 (raw encoder counts) or 0x6064 (command units)
  uint32_t posPerRev;     // position counts per motor rev for posIndex
  bool     havePos;       // a baseline position has been received
  int32_t  lastRaw;       // last raw 32-bit position
  int64_t  totalCounts;   // unwrapped position travelled since start (no overflow)
  int32_t  velCounts;     // actual velocity, command units / s (606Ch)
  uint32_t lastFrameMs;   // millis() of the last feedback frame
  uint32_t histUs[FB_HIST];     // ring buffer of (arrival time, unwrapped position) for the smoothed rpm
  int64_t  histPos[FB_HIST];
  uint8_t  histHead;            // next slot to write
  uint8_t  histCount;
};

extern Drive    drives[NUM_DRIVES];
extern uint32_t canBaud;       // current CAN bit rate (may change after a baud scan)
extern int32_t  motorMaxRpm;   // smallest motor max speed of the online drives, 0 = unknown (no cap)
extern bool     emergency;     // latched when a drive stops acknowledging; cleared after all drives restart

// CANopen object indexes (DS301 / DSP402)
static const uint16_t OD_HEARTBEAT_CONSUMER = 0x1016;  // sub 1: (producer node ID << 16) | timeout ms
static const uint16_t OD_RPDO1_COMM    = 0x1400;  // sub 1: COB-ID, sub 2: transmission type
static const uint16_t OD_RPDO1_MAP     = 0x1600;
static const uint16_t OD_TPDO1_COMM    = 0x1800;  // sub 1: COB-ID, sub 2: transmission type
static const uint16_t OD_TPDO1_MAP     = 0x1A00;
static const uint16_t OD_CONTROLWORD   = 0x6040;
static const uint16_t OD_STATUSWORD    = 0x6041;
static const uint16_t OD_ERROR_CODE    = 0x603F;
static const uint16_t OD_MODE_OF_OP    = 0x6060;
static const uint16_t OD_PROFILE_ACCEL = 0x6083;
static const uint16_t OD_PROFILE_DECEL = 0x6084;
static const uint16_t OD_FEED_CONSTANT = 0x6092;  // sub 1: command units per motor rev
static const uint16_t OD_TARGET_VEL    = 0x60FF;
static const uint16_t OD_VELOCITY_ACTUAL = 0x606C;  // counts/s
static const uint16_t OD_POSITION_INTERNAL = 0x6063;  // raw encoder counts (finest resolution)
static const uint16_t OD_POSITION_ACTUAL   = 0x6064;  // command units
static const uint16_t OD_TARGET_POS    = 0x607A;  // profile position target, command units
static const uint16_t OD_PROFILE_VEL   = 0x6081;  // profile position speed, command units / s
static const uint16_t OD_ENCODER_RES   = 0x608F;  // sub 1: encoder counts per motor rev, read-only
static const uint16_t OD_PR0_08        = 0x2008;  // Pr0.08 pulses per rev (overrides 6092h if != 0)
static const uint16_t OD_MOTOR_RATED_RPM = 0x2710;  // Pr7.10, read-only
static const uint16_t OD_MOTOR_MAX_RPM   = 0x2711;  // Pr7.11, read-only; drive faults (Er1A0) at 1.2x this

static const uint8_t MODE_PROFILE_POSITION = 1;
static const uint8_t MODE_PROFILE_VELOCITY = 3;

static const uint8_t NMT_START  = 0x01;
static const uint8_t NMT_PRE_OP = 0x80;
static const uint8_t NMT_RESET  = 0x81;
