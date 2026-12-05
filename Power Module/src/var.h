#include <Arduino.h>

#ifndef VAR_H
#define VAR_H

extern int pEnd;
extern int pin_1;
extern int pin_2;
extern int pin_3;
extern int data;
extern int pTurn;
extern int pStart;
extern int statusPin_1;
extern int statusPin_2;
extern int statusPin_3;
extern int maxbackLedPix;

extern bool startAlter;

void handlePixel();
void handleTurnPixel();
uint32_t getTeensySerial(void);
bool handlePin(bool var, int pin);
void receiveEvent(int bytesReceived);


//temoperature
extern unsigned long lastTempRead ;
extern float MotorL_temp, MotorR_temp;
#endif