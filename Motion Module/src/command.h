#pragma once
// Motion command codes -> wheel speeds, stop ramps, boost / speed settings.
#include <Arduino.h>

void    loadNormalRpm();       // restore the saved normal speed from EEPROM
int32_t currentNormalRpm();
void    setCommand(int v);     // feed a received command code
void    stopCommand();         // stop now, bypassing the stray-zero filter
void    updateMotion();        // call every loop(): turns the current command into drive targets
