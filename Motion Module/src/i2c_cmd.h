#pragma once
// I2C slave: receives the ASCII command number from the sender.
void i2cInit();
void handleI2c();   // call every loop(): passes a received command to setCommand()
