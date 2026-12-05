#pragma once
// Debug status line over USB serial: which codes arrived, what the module is doing with them, and the actual
// wheel rpm. ON at boot; type d on the serial terminal to stop / start it. Printing only - changes no motion.
#include <Arduino.h>

void debugRx(int code, bool fromSerial);        // a command code arrived (safe to call from the I2C interrupt)
void debugBadI2c(const char *bytes, uint8_t n); // an I2C message that is not an ASCII number (interrupt safe)
void debugI2cOverwritten();                     // a code was replaced by the next one before loop() took it
bool toggleDebugPrint();                        // returns the new state
void debugTick();                               // call every loop()
