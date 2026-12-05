#include <var.h>
#include <stdint.h>
#include <Arduino.h>
#include <i2c_driver.h>
#include <i2c_driver_wire.h>

bool handlePin(bool var, int pin) {
    if(var == false) {
        digitalWrite(pin, HIGH);
        return true;
    } else {
        digitalWrite(pin, LOW);
        return false;
    }
}

void handlePixel() {
    if(pStart == 0) {
        startAlter = true;
    } else if(pStart == (maxbackLedPix-1)/2) {
        startAlter = false;
    }
}

void handleTurnPixel() {
    if(pStart == 0) {
        startAlter = true;
    } else if(pStart == maxbackLedPix-1) {
        startAlter = false;
    }
}

uint32_t getTeensySerial() {
	uint32_t num;
	num = HW_OCOTP_MAC0 & 0xFFFFFF;
	if (num < 10000000) {  
      num = num * 10;
      return num;
	}  else { 
      return num;
  }
}

void receiveEvent(int bytesReceived) {
    char buf[8];
    int  n = 0;
    bool toggle = false;
    while (Wire.available()) {
        char c = (char)Wire.read();
        if (c == 'b') {
            toggle = true;
        } else if (c >= '0' && c <= '9') {
            if (n < (int)sizeof(buf) - 1) buf[n++] = c;
        }
    }
    if (toggle) {
        // The first 'b' after power-up is ignored; every later one toggles the front light.
        static bool firstSeen = false;
        if (firstSeen) statusPin_3 = handlePin(statusPin_3, pin_3);
        else firstSeen = true;
    }
    if (n > 0) {
        buf[n] = '\0';
        data = atoi(buf);
    }
}