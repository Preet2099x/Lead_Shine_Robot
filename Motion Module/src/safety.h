#pragma once
// Acknowledgment (SYNC / TPDO1) monitoring and the emergency latch.
void ackTick();       // every CYCLE_MS: count missed acknowledgments, send SYNC, latch emergency
void recoverTick();   // during an emergency: restart the drives once they answer again
void setManualEmergency(bool on);   // 68 = on, 67 = off; EMERGENCY_PIN is HIGH while it is on
bool manualEmergency();
