#include <Arduino.h>

#include <cstdio>

#include "mbed.h"

#include "app_config.h"
#include "app_shared.h"
#include "battery.h"
#include "ble_link.h"
#include "console.h"
#include "idle_policy.h"
#include "power_manager.h"
#include "status_led.h"
#include "tasks.h"

namespace app {

namespace {

using synapsense::DetectorOutput;
using synapsense::DetectorState;

const uint32_t kCancelledTextMs = 3000;  // how long "CANCELLED" stays before "MONITORING" returns
const size_t kTextSize = kBleAlertTextLength + 1;

const LedPattern &patternFor(DetectorState state, bool acknowledged, bool connected) {
    switch (state) {
        case DetectorState::PreAlert:
            return kPatternPreAlert;
        case DetectorState::Alert:
            return kPatternAlert;
        case DetectorState::Recovery:
            if (!acknowledged) {
                return kPatternRecovery;
            }
            break;
        case DetectorState::Fault:
            return kPatternFault;
        default:
            break;
    }
    return connected ? kPatternConnected : kPatternMonitoring;
}

// Writes the phone text for a state change (at most 20 characters, so it fits
// one BLE packet). Returns false when the change is not worth a notification.
bool describe(const DetectorOutput &o, char *text) {
    // Values are clamped so the text can never exceed the 20-character packet.
    const unsigned event = o.eventId % 100;
    const unsigned confidence = o.confidence > 100 ? 100 : o.confidence;
    const unsigned seconds = o.eventDurationS > 999 ? 999 : o.eventDurationS;
    switch (o.state) {
        case DetectorState::PreAlert: {
            const unsigned tenthsHz = static_cast<unsigned>(o.clonicPeakHz * 10.0f + 0.5f) % 1000;
            snprintf(text, kTextSize, "WARNING %u.%uHz", tenthsHz / 10, tenthsHz % 10);
            return true;
        }
        case DetectorState::Alert:
            if (o.previousState == DetectorState::Recovery) {
                return false;  // same event resumed: do not alert twice
            }
            snprintf(text, kTextSize, "ALERT #%u %u%% %us", event, confidence, seconds);
            return true;
        case DetectorState::Recovery:
            if (o.acknowledged) {
                snprintf(text, kTextSize, "DISMISSED");
            } else {
                snprintf(text, kTextSize, "END #%u %us", event, seconds);
            }
            return true;
        case DetectorState::Monitoring:
            if (o.previousState == DetectorState::Suspect) {
                return false;  // an internal stage the phone never heard about
            }
            if (o.previousState == DetectorState::PreAlert) {
                snprintf(text, kTextSize, "CANCELLED");
            } else if (o.stillAfterEvent) {
                snprintf(text, kTextSize, "NO MOVEMENT #%u", event);
            } else {
                snprintf(text, kTextSize, "MONITORING");
            }
            return true;
        case DetectorState::Fault:
            snprintf(text, kTextSize, "FAULT: SENSOR");
            return true;
        case DetectorState::Suspect:
            return false;
    }
    return false;
}

}  // namespace

void alertTask() {
    static StatusLed led;
    static BleLink ble;
    static Battery battery;

    led.show(kPatternMonitoring);
    battery.begin();
    stats.bleReady = ble.begin();
    if (!stats.bleReady) {
        console::print("BLE init failed: LED alerts only\n");
    }

    DetectorState shownState = DetectorState::Monitoring;
    bool acknowledged = false;
    bool connected = false;
    uint32_t revertTextAtMs = 0;      // 0 = nothing scheduled
    uint32_t nextBatteryMs = 0;
    synapsense::IdleGate idleGate;
    uint32_t preparingSinceMs = 0;

    while (true) {
        // Consumer side of the queue: sleeps until the detector reports a
        // state change, but wakes at least every 100 ms for BLE housekeeping.
        AlertMessage *message = alertMail.try_get_for(kAlertLoopPeriod);
        if (message != nullptr) {
            const DetectorOutput output = message->output;
            alertMail.free(message);

            shownState = output.state;
            acknowledged = output.acknowledged;
            char text[kTextSize];
            if (stats.bleReady && describe(output, text)) {
                ble.setAlertText(text);
                stats.notifications = stats.notifications + 1;
                const bool cancelled = output.state == DetectorState::Monitoring &&
                                       output.previousState == DetectorState::PreAlert;
                revertTextAtMs = cancelled ? millis() + kCancelledTextMs : 0;
                console::print("BLE,%s\n", text);
            }
        }

        const uint32_t now = millis();
        const uint32_t busyStartUs = micros();
        if (stats.bleReady) {
            ble.poll();
            connected = ble.connected();
            stats.bleConnected = connected;
            if (ble.takeAcknowledge()) {
                power::pendingEvent = false;  // explicit phone acknowledgement, even after Recovery
                acknowledgeRequested = true;  // handled by the processing thread
            }
            if (revertTextAtMs != 0 && static_cast<int32_t>(now - revertTextAtMs) >= 0) {
                ble.setAlertText("MONITORING");
                revertTextAtMs = 0;
            }
        }
        led.show(patternFor(shownState, acknowledged, connected));

        if (static_cast<int32_t>(now - nextBatteryMs) >= 0) {
            const uint16_t millivolts = battery.readMillivolts();
            const uint8_t percent = Battery::percentFromMillivolts(millivolts);
            stats.batteryMv = millivolts;
            stats.batteryPercent = percent;
            if (stats.bleReady) {
                ble.setBatteryPercent(percent);
            }
            nextBatteryMs = now + kBatteryPeriodMs;
        }

        const uint32_t busyUs = micros() - busyStartUs;
        stats.alertBusyLastUs = busyUs;
        if (busyUs > stats.alertBusyMaxUs) {
            stats.alertBusyMaxUs = busyUs;
        }
        stats.alertBeats = stats.alertBeats + 1;

        const Latest latest = readLatest();
        // Read timestamps BEFORE the clock, so a preempting sampler cannot
        // make a fresh timestamp look 2^32 ms old through unsigned subtraction.
        const uint32_t lastMotion = power::lastMotionMs;
        const uint32_t lastSample = power::lastSampleMs;
        const uint32_t lastResult = power::lastResultMs;
        const uint32_t powerNow = millis();
        const bool allowed = power::enabled && stats.bleReady && !connected && !power::usbPresent() &&
                             !imuFault && stats.hops > 0 &&
                             (power::requested || powerNow - lastResult < kProcessingStaleMs) &&
                             synapsense::detectorAllowsIdleSleep(latest.output.state, power::pendingEvent,
                                                               kRequireEventAcknowledgementBeforeSleep);
        if (power::requested.load()) {
            // Freshness is intentionally not tested here: sampler has stopped.
            // Both acknowledgements ensure no detector result is still in flight.
            if (!allowed || power::samplerFailed ||
                (power::samplerArmed && power::motionWakeAsserted()) ||
                powerNow - preparingSinceMs > kSleepPrepareTimeoutMs) {
                power::requested = false;
                idleGate.reset(powerNow);
                console::print("POWER: sleep cancelled, restoring sampling\n");
            } else if (power::samplerArmed && power::processingParked) {
                // Re-read after parking, not a stale pre-transition decision.
                if (!synapsense::detectorAllowsIdleSleep(readLatest().output.state, power::pendingEvent,
                                                       kRequireEventAcknowledgementBeforeSleep)) {
                    power::requested = false;
                    idleGate.reset(powerNow);
                    continue;
                }
                if (!ble.endIfDisconnected()) {
                    power::requested = false;
                    idleGate.reset(powerNow);
                    continue;
                }
                led.off();
                power::systemOff();
            }
        } else if (!power::samplerParked && !power::processingParked &&
                   idleGate.update(powerNow, allowed, lastMotion, lastSample, kIdleSleepMs)) {
            preparingSinceMs = powerNow;
            power::requested = true;
            hopReady.release();  // park processing promptly instead of waiting for its 3 s timeout
        }
    }
}

}  // namespace app
