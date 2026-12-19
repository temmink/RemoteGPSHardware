#include "battery.h"
#include "board.h"

// Typical LiPo open-circuit voltage at 100, 90 ... 0 %.
static const uint16_t OCV_MV[11] = {4190, 4050, 3990, 3890, 3800, 3720, 3630, 3530, 3420, 3300, 3100};

void batteryBegin() {
    analogSetPinAttenuation(PIN_BAT_ADC, ADC_2_5db);  // high-resistance divider
    pinMode(PIN_BAT_CTRL, INPUT_PULLDOWN);             // divider off between reads
}

// The divider is switched on through a pull-up, as Meshtastic does on this
// board (ADC_USE_PULLUP), and off again so it does not drain the cell.
BatteryReading batteryRead() {
    pinMode(PIN_BAT_CTRL, INPUT_PULLUP);
    delay(10);
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
    pinMode(PIN_BAT_CTRL, INPUT_PULLDOWN);

    float mv = sum / 16.0f * BAT_MULTIPLIER;
    BatteryReading r{mv / 1000.0f, -1};
    if (mv < 2500 || mv > 4400) return r;  // no cell, or USB without one
    if (mv >= OCV_MV[0]) {
        r.percent = 100;
    } else if (mv <= OCV_MV[10]) {
        r.percent = 0;
    } else {
        for (int i = 1; i < 11; i++) {
            if (mv >= OCV_MV[i]) {
                float part = (mv - OCV_MV[i]) / float(OCV_MV[i - 1] - OCV_MV[i]);
                r.percent = int(100 - (i - part) * 10 + 0.5f);
                break;
            }
        }
    }
    return r;
}
