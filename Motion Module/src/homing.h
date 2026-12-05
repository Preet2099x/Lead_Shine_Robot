#pragma once
// TEST feature: send both wheels back to zero.
//   homingStart(false): angle 0 only, the shortest way (the 0 deg of the printed wheel angle)     - 'h'
//   homingStart(true) : full return, angle 0 AND revolutions 0 (where the travel counter was zeroed) - 'r'
bool homingStart(bool full = true);   // default: full return to 0 revolutions and 0 degrees
void homingAbort();    // stop the move and go back to velocity mode (also done by any new motion command)
bool homingActive();
void homingTick();     // call every loop()
