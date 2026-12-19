#pragma once
// The board's own LiPo, read through the Tracker V1.1's switched divider.
#include <Arduino.h>

struct BatteryReading {
    float volts;     // < 0: no reading
    int percent;     // -1: unknown (no battery, or on USB without one)
};

void batteryBegin();
BatteryReading batteryRead();
