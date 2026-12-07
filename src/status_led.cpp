#include "status_led.h"

#include <Arduino.h>

namespace {

const LedStep kMonitoringSteps[] = {{kLedBlue, 30}, {kLedOff, 3970}};
const LedStep kConnectedSteps[] = {{kLedBlue, 30}, {kLedOff, 150}, {kLedBlue, 30}, {kLedOff, 3790}};
const LedStep kPreAlertSteps[] = {{kLedRed, 100}, {kLedOff, 100}};
const LedStep kAlertSteps[] = {{kLedRed, 1000}};
const LedStep kRecoverySteps[] = {{kLedRed, 500}, {kLedOff, 500}};
const LedStep kFaultSteps[] = {{kLedRed, 150}, {kLedBlue, 150}};

template <size_t N>
constexpr LedPattern makePattern(const LedStep (&steps)[N]) {
    return {steps, static_cast<uint8_t>(N)};
}

const int kLedActiveLow = 1;  // the on-board LEDs light when the pin is low

}  // namespace

const LedPattern kPatternMonitoring = makePattern(kMonitoringSteps);
const LedPattern kPatternConnected = makePattern(kConnectedSteps);
const LedPattern kPatternPreAlert = makePattern(kPreAlertSteps);
const LedPattern kPatternAlert = makePattern(kAlertSteps);
const LedPattern kPatternRecovery = makePattern(kRecoverySteps);
const LedPattern kPatternFault = makePattern(kFaultSteps);

StatusLed::StatusLed()
    : red_(digitalPinToPinName(LEDR), kLedActiveLow), blue_(digitalPinToPinName(LEDB), kLedActiveLow) {}

void StatusLed::show(const LedPattern &pattern) {
    if (pattern_ == &pattern) {
        return;
    }
    // The timer callback reads these fields from interrupt context, so they
    // must change together.
    core_util_critical_section_enter();
    timer_.detach();
    pattern_ = &pattern;
    stepIndex_ = 0;
    core_util_critical_section_exit();
    nextStep();
}

void StatusLed::nextStep() {
    if (pattern_ == nullptr) return;
    const LedStep &step = pattern_->steps[stepIndex_];
    red_ = (step.leds & kLedRed) ? !kLedActiveLow : kLedActiveLow;
    blue_ = (step.leds & kLedBlue) ? !kLedActiveLow : kLedActiveLow;
    stepIndex_ = static_cast<uint8_t>((stepIndex_ + 1) % pattern_->stepCount);
    timer_.attach(mbed::callback(this, &StatusLed::nextStep), std::chrono::milliseconds(step.milliseconds));
}

void StatusLed::off() {
    core_util_critical_section_enter();
    timer_.detach();
    pattern_ = nullptr;
    red_ = kLedActiveLow;
    blue_ = kLedActiveLow;
    core_util_critical_section_exit();
}
