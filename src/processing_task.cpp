#include <Arduino.h>

#include <cstring>

#include "mbed.h"

#include "app_config.h"
#include "app_shared.h"
#include "console.h"
#include "detector_config.h"
#include "power_manager.h"
#include "tasks.h"

namespace app {

namespace {

using synapsense::DetectorOutput;
using synapsense::DetectorState;
using synapsense::RawSample;
using synapsense::WindowFeatures;
namespace cfg = synapsense::config;

// These are too large for the thread stack, so they are static.
RawSample window[cfg::kWindowSamples];
RawSample eventSnapshot[cfg::kWindowSamples];  // the window that confirmed the last alert
uint8_t snapshotEventId = 0;
synapsense::FeatureExtractor extractor;
synapsense::SeizureDetector detector;

long milli(float value) {
    return lroundf(value * 1000.0f);
}

void sendToAlertTask(const DetectorOutput &output) {
    AlertMessage *message = alertMail.try_alloc();
    if (message == nullptr) {
        stats.droppedAlerts = stats.droppedAlerts + 1;  // queue full: never block the detector
        return;
    }
    message->output = output;
    alertMail.put(message);
}

void printRawHop(uint32_t totalCount) {
    const uint32_t firstSeq = totalCount - cfg::kHopSamples;
    for (size_t i = 0; i < cfg::kHopSamples; i++) {
        const RawSample &s = window[cfg::kWindowSamples - cfg::kHopSamples + i];
        console::print("R,%lu,%d,%d,%d,%d,%d,%d\n", static_cast<unsigned long>(firstSeq + i), s.accel[0],
                       s.accel[1], s.accel[2], s.gyro[0], s.gyro[1], s.gyro[2]);
    }
}

// Teleplot format (">name:value"), integer units because this printf has no floats.
void printFeatures(const WindowFeatures &f, const DetectorOutput &o) {
    console::print(">score:%u\n>state:%u\n>accelBand_mg:%ld\n>accelRatio_pct:%ld\n>gyroBand_dps:%ld\n"
                   ">gyroRatio_pct:%ld\n>rhythm_pct:%ld\n>active_pct:%ld\n>peak_mHz:%ld\n",
                   o.score, static_cast<unsigned>(o.state), milli(f.accelBandRmsG),
                   lroundf(f.accelBandRatio * 100.0f), lroundf(f.gyroBandRmsDps),
                   lroundf(f.gyroBandRatio * 100.0f), lroundf(f.rhythmicity * 100.0f),
                   lroundf(f.activeFraction * 100.0f), milli(f.clonicPeakHz));
}

void printSnapshot() {
    if (snapshotEventId == 0) {
        console::print("E,none\n");
        return;
    }
    for (size_t i = 0; i < cfg::kWindowSamples; i++) {
        const RawSample &s = eventSnapshot[i];
        console::print("E,%u,%u,%d,%d,%d,%d,%d,%d\n", snapshotEventId, static_cast<unsigned>(i), s.accel[0],
                       s.accel[1], s.accel[2], s.gyro[0], s.gyro[1], s.gyro[2]);
    }
}

}  // namespace

void processingTask() {
    uint32_t lastTotal = 0;

    while (true) {
        if (power::requested.load()) {
            power::processingParked = true;
            while (power::requested.load() || power::samplerParked.load()) {
                stats.processingBeats = stats.processingBeats + 1;
                rtos::ThisThread::sleep_for(std::chrono::milliseconds(20));
            }
            lastTotal = 0;
            power::processingParked = false;
        }
        // Sleep until the sampler has collected another hop. No hop for several
        // seconds means the sensor has stopped delivering data.
        const bool signaled = hopReady.try_acquire_for(kHopTimeout);
        if (power::requested.load()) continue;  // intentional pause is not a sensor fault
        const bool fault = !signaled || imuFault;

        Latest latest = {};
        uint32_t total = 0;
        uint32_t startUs = 0;
        if (!fault) {
            if (!sampleStore.copyLatest(window, total)) {
                stats.processingBeats = stats.processingBeats + 1;
                continue;  // the first window is still filling
            }
            if (lastTotal != 0 && total - lastTotal > cfg::kHopSamples + cfg::kHopSamples / 2) {
                stats.skippedHops = stats.skippedHops + 1;
            }
            lastTotal = total;

            startUs = micros();
            extractor.compute(window, latest.features);
        }

        if (acknowledgeRequested.exchange(false)) {
            detector.acknowledge();
        }
        latest.output = detector.update(latest.features, fault);
        const DetectorOutput &out = latest.output;
        if (out.stateChanged && out.state == DetectorState::Alert &&
            out.previousState != DetectorState::Recovery) {
            power::pendingEvent = true;
        }

        if (!fault) {
            const uint32_t elapsedUs = micros() - startUs;
            stats.computeLastUs = elapsedUs;
            if (elapsedUs > stats.computeMaxUs) {
                stats.computeMaxUs = elapsedUs;
            }
        }
        publishLatest(latest);
        power::lastResultMs = millis();

        if (out.stateChanged) {
            // Keep the data that confirmed a new alert, for later inspection.
            if (out.state == DetectorState::Alert && out.eventId != snapshotEventId) {
                memcpy(eventSnapshot, window, sizeof(eventSnapshot));
                snapshotEventId = out.eventId;
            }
            sendToAlertTask(out);
            console::print("STATE,%lu,%s,%s,score=%u,conf=%u,event=%u,dur=%u\n",
                           static_cast<unsigned long>(millis()), synapsense::stateName(out.previousState),
                           synapsense::stateName(out.state), out.score, out.confidence, out.eventId,
                           out.eventDurationS);
        }

        if (!fault && console::rawStreamEnabled()) {
            printRawHop(total);
        }
        if (!fault && console::featureStreamEnabled()) {
            printFeatures(latest.features, out);
        }
        if (console::takeSnapshotRequest()) {
            printSnapshot();
        }

        stats.hops = stats.hops + 1;
        stats.processingBeats = stats.processingBeats + 1;
    }
}

}  // namespace app
