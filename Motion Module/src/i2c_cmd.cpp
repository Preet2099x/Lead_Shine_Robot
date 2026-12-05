#include "i2c_cmd.h"
#include <Wire.h>
#include "var.h"
#include "command.h"
#include "debug_print.h"

// ---------------- I2C commands ----------------

// Runs in interrupt context: only stash the number, setCommand() runs from loop().
static volatile int  i2cValue = 0;
static volatile bool i2cNew = false;

static void receiveEvent(int bytesReceived) {
  char buf[16];
  uint8_t n = 0;
  while (Wire.available()) {
    char c = Wire.read();
    if (n < sizeof(buf) - 1) buf[n++] = c;
  }
  buf[n] = '\0';
  char *p = buf;
  while (*p == ' ' || *p == '\r' || *p == '\n') p++;
  if ((*p >= '0' && *p <= '9') || *p == '-') {
    if (i2cNew) debugI2cOverwritten();
    i2cValue = atoi(p);
    i2cNew = true;
    debugRx(i2cValue, false);
  } else {
    debugBadI2c(buf, n);
  }
}

void handleI2c() {
  if (!i2cNew) return;
  noInterrupts();
  int v = i2cValue;
  i2cNew = false;
  interrupts();
  setCommand(v);
}

void i2cInit() {
  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(receiveEvent);
}
