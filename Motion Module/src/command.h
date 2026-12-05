#pragma once
// Motion command codes -> wheel speeds, stop ramps, boost / speed settings.
#include <Arduino.h>
#include "config.h"

// Snapshot of the motion state, for the debug print. Speeds are motor rpm, + = forward, [0] = L, [1] = R.
struct CommandStatus {
  int     cmd;               // current motion code, 0 = stop
  bool    knownMotion;       // cmd is a code that moves the wheels
  int     brakeCode;         // 62 / 72 while a one-wheel brake is requested, else 0
  uint8_t brakeMask;         // wheel actually braked: bit 0 = L, bit 1 = R, 0 = none
  bool    brakeLock;         // stopped by 62 + 72 together
  bool    ramping;           // a speed curve is running
  bool    straightBoost, turnBoost;
  int32_t goal[NUM_DRIVES];  // where the current motion is heading
  int32_t now[NUM_DRIVES];   // what is commanded to the drives right now
};

CommandStatus commandStatus();
void    loadNormalRpm();       // restore the saved normal speed from EEPROM
int32_t currentNormalRpm();
void    setCommand(int v);     // feed a received command code
void    stopCommand();         // stop now, bypassing the stray-zero filter
void    updateMotion();        // call every loop(): turns the current command into drive targets
