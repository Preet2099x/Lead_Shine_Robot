#include "can_bus.h"

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;  // pin 22 = CTX1, pin 23 = CRX1
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can2;  // pin 1  = CTX2, pin 0  = CRX2

bool canWrite(uint8_t port, const CAN_message_t &m) { return port == 2 ? can2.write(m) : can1.write(m); }
bool canRead(uint8_t port, CAN_message_t &m)        { return port == 2 ? can2.read(m)  : can1.read(m); }
void canSetBaud(uint32_t baud)                      { can1.setBaudRate(baud); can2.setBaudRate(baud); }
const char *canPins(uint8_t port)                   { return port == 2 ? "pin 1 TX / pin 0 RX" : "pin 22 TX / pin 23 RX"; }
void canInit() { can1.begin(); can2.begin(); canSetBaud(canBaud); }

// ---------------- CAN / CANopen helpers ----------------

// Sends the Teensy's heartbeat when due. Called from every wait loop too, so the drive watchdog never
// trips while the Teensy is busy (SDO waits, enabling, ...).
static void heartbeatTick() {
  static uint32_t last = 0;
  if (!DRIVE_WATCHDOG || millis() - last < HEARTBEAT_MS) return;
  last = millis();
  bool sent[3] = {false, false, false};
  for (Drive &d : drives) {
    if (!d.configured || sent[d.port]) continue;  // only on buses with a drive, an unacked frame would jam the bus
    CAN_message_t m;
    m.id = 0x700u + MASTER_NODE_ID;
    m.len = 1;
    m.buf[0] = 0x05;  // NMT state "operational"
    canWrite(d.port, m);
    sent[d.port] = true;
  }
}

Drive *findDrive(uint8_t port, uint8_t id) {
  for (Drive &d : drives)
    if (d.port == port && d.id == id) return &d;
  return nullptr;
}

static void handleAsyncFrame(uint8_t port, const CAN_message_t &m) {
  if (m.id > 0x700 && m.id <= 0x77F && m.len >= 1 && m.buf[0] == 0x00) {
    if (Drive *d = findDrive(port, m.id - 0x700)) {
      d->bootupSeen = true;
      if (d->configured) d->needsSetup = true;  // drive rebooted while running: reconfigure it
    }
  } else if (m.id > 0x180 && m.id <= 0x1FF) {
    if (Drive *d = findDrive(port, m.id - 0x180)) {  // TPDO1 = acknowledgment + position + velocity
      d->acked = true;
      if (m.len >= 8) {
        int32_t raw = (int32_t)((uint32_t)m.buf[0] | ((uint32_t)m.buf[1] << 8) | ((uint32_t)m.buf[2] << 16) | ((uint32_t)m.buf[3] << 24));
        int32_t vel = (int32_t)((uint32_t)m.buf[4] | ((uint32_t)m.buf[5] << 8) | ((uint32_t)m.buf[6] << 16) | ((uint32_t)m.buf[7] << 24));
        if (d->havePos) d->totalCounts += (int32_t)((uint32_t)raw - (uint32_t)d->lastRaw);  // wrap-safe delta
        d->lastRaw = raw;
        d->havePos = true;
        d->velCounts = vel;
        d->lastFrameMs = millis();
        d->histUs[d->histHead] = micros();
        d->histPos[d->histHead] = d->totalCounts;
        d->histHead = (d->histHead + 1) % FB_HIST;
        if (d->histCount < FB_HIST) d->histCount++;
      }
    }
  } else if (m.id > 0x080 && m.id <= 0x0FF && m.len >= 3) {
    uint16_t code = m.buf[0] | (m.buf[1] << 8);
    Serial.printf("EMCY CAN%u node %lu: error code 0x%04X, error register 0x%02X\n",
                  port, (unsigned long)(m.id - 0x080), code, m.buf[2]);
  }
}

void pollCan() {
  CAN_message_t m;
  while (canRead(1, m)) handleAsyncFrame(1, m);
  while (canRead(2, m)) handleAsyncFrame(2, m);
  heartbeatTick();
}

void sendNmt(uint8_t port, uint8_t command, uint8_t node) {
  CAN_message_t m;
  m.id = 0x000;
  m.len = 2;
  m.buf[0] = command;
  m.buf[1] = node;
  canWrite(port, m);
}

void sendSync(uint8_t port) {
  CAN_message_t m;
  m.id = 0x080;
  m.len = 0;
  canWrite(port, m);
}

// Time for a few CAN frames to leave the controller at the current baud rate
void waitFramesOnBus(uint8_t frames) {
  delayMicroseconds(max<uint32_t>(200, (uint32_t)frames * 135u * 1000000u / canBaud * 2u));
}

// Sends an SDO request and waits for the matching reply. Returns false on timeout/abort.
static bool sdoTransfer(uint8_t port, uint8_t node, const uint8_t req[8], uint8_t reply[8],
                        uint32_t timeoutMs = 100, bool quiet = false) {
  CAN_message_t tx;
  tx.id = 0x600u + node;
  tx.len = 8;
  memcpy(tx.buf, req, 8);
  canWrite(port, tx);

  uint32_t start = millis();
  CAN_message_t rx;
  while (millis() - start < timeoutMs) {
    heartbeatTick();
    if (!canRead(port, rx)) continue;
    if (rx.id != 0x580u + node || rx.len < 8 ||
        rx.buf[1] != req[1] || rx.buf[2] != req[2] || rx.buf[3] != req[3]) {
      handleAsyncFrame(port, rx);
      continue;
    }
    memcpy(reply, rx.buf, 8);
    if (rx.buf[0] == 0x80) {
      uint32_t abortCode = rx.buf[4] | (rx.buf[5] << 8) | (rx.buf[6] << 16) | ((uint32_t)rx.buf[7] << 24);
      if (!quiet)
        Serial.printf("CAN%u node %u: SDO abort 0x%04X:%02X code 0x%08lX\n",
                      port, node, req[1] | (req[2] << 8), req[3], (unsigned long)abortCode);
      return false;
    }
    return true;
  }
  if (!quiet)
    Serial.printf("CAN%u node %u: SDO timeout 0x%04X:%02X (no reply)\n", port, node, req[1] | (req[2] << 8), req[3]);
  return false;
}

// size = 1, 2 or 4 bytes
bool sdoWrite(const Drive &d, uint16_t index, uint8_t sub, uint32_t value, uint8_t size) {
  static const uint8_t cmdForSize[5] = {0, 0x2F, 0x2B, 0x27, 0x23};
  uint8_t req[8] = {cmdForSize[size], (uint8_t)index, (uint8_t)(index >> 8), sub,
                    (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)};
  uint8_t reply[8];
  return sdoTransfer(d.port, d.id, req, reply) && reply[0] == 0x60;
}

static bool decodeSdoRead(const uint8_t reply[8], int32_t &value) {
  uint32_t raw = reply[4] | (reply[5] << 8) | (reply[6] << 16) | ((uint32_t)reply[7] << 24);
  switch (reply[0]) {
    case 0x4F: value = (int8_t)raw;  return true;
    case 0x4B: value = (int16_t)raw; return true;
    case 0x47: value = (int32_t)(raw << 8) >> 8; return true;
    case 0x43: value = (int32_t)raw; return true;
    default:   return false;
  }
}

// Reads an expedited value, sign-extended according to the size the drive reports.
bool sdoRead(const Drive &d, uint16_t index, uint8_t sub, int32_t &value, bool quiet) {
  uint8_t req[8] = {0x40, (uint8_t)index, (uint8_t)(index >> 8), sub, 0, 0, 0, 0};
  uint8_t reply[8];
  return sdoTransfer(d.port, d.id, req, reply, 100, quiet) && decodeSdoRead(reply, value);
}
