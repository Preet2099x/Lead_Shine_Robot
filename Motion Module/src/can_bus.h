#pragma once
// CAN transport + CANopen basics: NMT, SYNC, heartbeat, SDO.
#include <Arduino.h>
#include <FlexCAN_T4.h>
#include "var.h"

void        canInit();                         // start both controllers at canBaud
void        canSetBaud(uint32_t baud);
bool        canWrite(uint8_t port, const CAN_message_t &m);
bool        canRead(uint8_t port, CAN_message_t &m);
const char *canPins(uint8_t port);
Drive      *findDrive(uint8_t port, uint8_t id);
void        pollCan();                         // drain both buses, handle async frames, send heartbeat
void        sendNmt(uint8_t port, uint8_t command, uint8_t node);
void        sendSync(uint8_t port);
void        waitFramesOnBus(uint8_t frames);
bool        sdoWrite(const Drive &d, uint16_t index, uint8_t sub, uint32_t value, uint8_t size);  // size = 1, 2 or 4
bool        sdoRead(const Drive &d, uint16_t index, uint8_t sub, int32_t &value, bool quiet = false);
