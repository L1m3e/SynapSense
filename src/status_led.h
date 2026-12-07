#pragma once

#include <cstdint>

#include "mbed.h"

// One step of a blink pattern: which LEDs are lit, and for how long.
struct LedStep {
    uint8_t leds;  // bit mask of kLedRed / kLedBlue
    uint16_t milliseconds;
};

struct LedPattern {
    const LedStep *steps;
    uint8_t stepCount;
};

constexpr uint8_t kLedOff = 0x00;
constexpr uint8_t kLedRed = 0x01;
constexpr uint8_t kLedBlue = 0x02;

// Patterns (the green LED is left to the battery charger).
extern const LedPattern kPatternMonitoring;  // short blue flash every 4 s
extern const LedPattern kPatternConnected;   // double blue flash: phone connected
extern const LedPattern kPatternPreAlert;    // fast red blink: hold still to cancel
extern const LedPattern kPatternAlert;       // solid red: alert sent
extern const LedPattern kPatternRecovery;    // slow red blink: event over
extern const LedPattern kPatternFault;       // red/blue alternating: device fault

// Plays a pattern in the background. Each step is scheduled with a low-power
// one-shot timer, so the CPU sleeps between LED edges instead of running a
// thread or a periodic tick just to blink.
class StatusLed {
public:
    StatusLed();
    void show(const LedPattern &pattern);
    void off();

private:
    void nextStep();  // runs in interrupt context

    mbed::DigitalOut red_;
    mbed::DigitalOut blue_;
    mbed::LowPowerTimeout timer_;
    const LedPattern *pattern_ = nullptr;
    uint8_t stepIndex_ = 0;
};
