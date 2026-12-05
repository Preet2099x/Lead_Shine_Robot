#pragma once
// USB serial command input (115200, type a line + Enter): same codes as the I2C commands.
void serialCmdInit();   // prints the help text
void serialCmdTick();   // call every loop(): parses typed lines and keeps the held motion alive
