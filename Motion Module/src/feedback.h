#pragma once
// Live wheel feedback from TPDO1: rpm and cumulative degrees travelled.
// Position is measured on the motor shaft (before belt / gearbox), so it is exact; the wheel values divide
// by GEAR_RATIO. Smoothed rpm uses the position change over RPM_FILTER_MS instead of a single speed sample.
#include <Arduino.h>

bool   feedbackValid(uint8_t i);
double liveRpm(uint8_t i);          // raw motor rpm from the drive's 606Ch (one sample, noisy under load), + = forward
double motorRpm(uint8_t i);         // smoothed motor rpm (from position over RPM_FILTER_MS)
double wheelRpm(uint8_t i);         // smoothed wheel-shaft rpm = motorRpm / GEAR_RATIO
double motorDegrees(uint8_t i);     // cumulative motor-shaft degrees since start (or last resetTravel)
double wheelDegrees(uint8_t i);     // cumulative wheel-shaft degrees = motorDegrees / GEAR_RATIO
void   resetTravel();
bool   toggleTelemetry();           // p on the serial terminal: start / stop the live printing, returns the new state
void   telemetryTick();            // prints rpm / travel over USB serial every TELEMETRY_MS
