#pragma once
// DS402 state machine, wheel speeds, ramps, enable / disable.
#include <Arduino.h>
#include "var.h"

enum Ds402State { ST_UNKNOWN, ST_NOT_READY, ST_SWITCH_ON_DISABLED, ST_READY, ST_SWITCHED_ON,
                  ST_OP_ENABLED, ST_QUICK_STOP, ST_FAULT_REACTION, ST_FAULT };

bool    readState(const Drive &d, Ds402State &state);
void    writeControlwordAll(uint16_t cw);
bool    anyOnline();
void    applySpeeds(const int32_t rpm[NUM_DRIVES]);    // applies rpm[i] to drives[i] at the same instant
void    zeroAllTargets();
void    setRamp(Drive &d, uint32_t rpmPerS);
void    setHardStopRamps();
bool    allEnabled();
bool    servoEnableAll();
bool    setSpeeds(const int32_t rpm[NUM_DRIVES]);      // enables the servos first if a non-zero speed is requested
