#include "var.h"

Drive    drives[NUM_DRIVES];
uint32_t canBaud     = CAN_BAUD_DEFAULT;  // must match the drives (scanned at boot if nothing answers)
int32_t  motorMaxRpm = 0;
bool     emergency   = false;
