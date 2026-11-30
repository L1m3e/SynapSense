#include "battery.h"

#include <Arduino.h>

#include "app_config.h"

namespace {

// Typical single-cell LiPo discharge curve, interpolated linearly.
struct CurvePoint {
    uint16_t millivolts;
    uint8_t percent;
};
const CurvePoint kCurve[] = {{4200, 100}, {3950, 75}, {3800, 50}, {3700, 25}, {3500, 5}, {3300, 0}};
const size_t kCurvePoints = sizeof(kCurve) / sizeof(kCurve[0]);

}  // namespace

void Battery::begin() {
    // P0.14 must stay LOW: it enables the divider, and driving it high while a
    // battery is connected would put the full battery voltage on the ADC pin.
    pinMode(PIN_VBAT_ENABLE, OUTPUT);
    digitalWrite(PIN_VBAT_ENABLE, LOW);
    // The internal reference keeps the reading correct even when the 3.3 V
    // rail sags on a nearly empty battery.
    analogReference(AR_INTERNAL2V4);
    analogReadResolution(12);
}

uint16_t Battery::readMillivolts() {
    const uint32_t raw = analogRead(PIN_VBAT);
    const uint32_t pinMv = raw * app::kAdcReferenceMv / app::kAdcFullScale;
    return static_cast<uint16_t>(pinMv * (app::kDividerTopKohm + app::kDividerBottomKohm) /
                                 app::kDividerBottomKohm);
}

uint8_t Battery::percentFromMillivolts(uint16_t millivolts) {
    if (millivolts >= kCurve[0].millivolts) {
        return 100;
    }
    for (size_t i = 1; i < kCurvePoints; i++) {
        if (millivolts >= kCurve[i].millivolts) {
            const uint32_t span = kCurve[i - 1].millivolts - kCurve[i].millivolts;
            const uint32_t above = millivolts - kCurve[i].millivolts;
            return static_cast<uint8_t>(kCurve[i].percent +
                                        above * (kCurve[i - 1].percent - kCurve[i].percent) / span);
        }
    }
    return 0;
}
