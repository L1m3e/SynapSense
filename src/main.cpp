/*
 * SynapSense - wrist-worn seizure detection and alerting
 * Embedded Challenge, Fall 2026
 *
 * Board: Seeed Studio XIAO nRF52840 Sense, "MBED over Arduino" framework.
 *
 * Structure (producer -> consumer):
 *
 *   IMU data-ready interrupt
 *        |  semaphore
 *   [sampler thread]  --mutex-protected rolling window-->  [processing thread]
 *                                                               |  mail queue
 *                                                          [alert thread] --> LED, BLE
 *
 * The main thread below is the supervisor: it feeds the hardware watchdog only
 * while all three threads are making progress, and serves the debug console.
 */
#include <Arduino.h>

#include "mbed.h"

#include "app_config.h"
#include "app_shared.h"
#include "console.h"
#include "tasks.h"
#include "power_manager.h"
#include "watchdog.h"

namespace {

rtos::Thread samplerThread(app::kSamplerPriority, app::kSamplerStackBytes, nullptr, "sampler");
rtos::Thread processingThread(app::kProcessingPriority, app::kProcessingStackBytes, nullptr, "processing");
rtos::Thread alertThread(app::kAlertPriority, app::kAlertStackBytes, nullptr, "alert");

// One entry per supervised thread: its heartbeat counter and how long it may stand still.
struct TaskWatch {
    const char *name;
    volatile uint32_t *beats;
    uint32_t staleMs;
    uint32_t lastBeats;
    uint32_t lastChangeMs;
    bool reported;
};

TaskWatch watches[] = {
    {"sampler", &app::stats.samplerBeats, app::kSamplerStaleMs, 0, 0, false},
    {"processing", &app::stats.processingBeats, app::kProcessingStaleMs, 0, 0, false},
    {"alert", &app::stats.alertBeats, app::kAlertStaleMs, 0, 0, false},
};

bool allTasksAlive(uint32_t now) {
    bool alive = true;
    for (TaskWatch &watch : watches) {
        const uint32_t beats = *watch.beats;
        if (beats != watch.lastBeats) {
            watch.lastBeats = beats;
            watch.lastChangeMs = now;
            watch.reported = false;
        } else if (now - watch.lastChangeMs > watch.staleMs) {
            alive = false;
            if (!watch.reported) {
                console::print("SUPERVISOR: %s thread is stuck, watchdog will reset\n", watch.name);
                watch.reported = true;
            }
        }
    }
    return alive;
}

void printStatus() {
    const app::Stats &s = app::stats;
    const app::Latest latest = app::readLatest();
    const uint32_t lastMotion = power::lastMotionMs;
    console::print("power: autoSleep=%d usb=%d pendingEvent=%d requireAck=%d quietMs=%lu idleTimeoutMs=%lu\n",
                   power::enabled ? 1 : 0, power::usbPresent() ? 1 : 0, power::pendingEvent ? 1 : 0,
                   app::kRequireEventAcknowledgementBeforeSleep ? 1 : 0,
                   static_cast<unsigned long>(millis() - lastMotion),
                   static_cast<unsigned long>(app::kIdleSleepMs));
    console::print("--- SynapSense status, uptime %lu s%s ---\n", static_cast<unsigned long>(millis() / 1000),
                   watchdog::wasResetByWatchdog() ? " (last reset: WATCHDOG)" : "");
    console::print("state=%s score=%u events=%u imuFault=%d\n", synapsense::stateName(latest.output.state),
                   latest.output.score, latest.output.eventId, app::imuFault.load() ? 1 : 0);
    console::print("sampler: samples=%lu rate=%lu mHz missed=%lu i2cErr=%lu timeouts=%lu recoveries=%lu maxUs=%lu\n",
                   static_cast<unsigned long>(s.samples), static_cast<unsigned long>(s.sampleRateMilliHz),
                   static_cast<unsigned long>(s.missedSamples), static_cast<unsigned long>(s.i2cErrors),
                   static_cast<unsigned long>(s.dataReadyTimeouts), static_cast<unsigned long>(s.imuRecoveries),
                   static_cast<unsigned long>(s.samplerMaxUs));
    console::print("processing: hops=%lu skipped=%lu computeUs=%lu maxUs=%lu droppedAlerts=%lu\n",
                   static_cast<unsigned long>(s.hops), static_cast<unsigned long>(s.skippedHops),
                   static_cast<unsigned long>(s.computeLastUs), static_cast<unsigned long>(s.computeMaxUs),
                   static_cast<unsigned long>(s.droppedAlerts));
    console::print("alert: ble=%d connected=%d notifications=%lu battery=%lu mV (%lu%%) loopUs=%lu maxUs=%lu\n",
                   s.bleReady ? 1 : 0, s.bleConnected ? 1 : 0, static_cast<unsigned long>(s.notifications),
                   static_cast<unsigned long>(s.batteryMv), static_cast<unsigned long>(s.batteryPercent),
                   static_cast<unsigned long>(s.alertBusyLastUs), static_cast<unsigned long>(s.alertBusyMaxUs));
    console::print("stack used/size: sampler %lu/%lu processing %lu/%lu alert %lu/%lu\n",
                   static_cast<unsigned long>(samplerThread.max_stack()),
                   static_cast<unsigned long>(samplerThread.stack_size()),
                   static_cast<unsigned long>(processingThread.max_stack()),
                   static_cast<unsigned long>(processingThread.stack_size()),
                   static_cast<unsigned long>(alertThread.max_stack()),
                   static_cast<unsigned long>(alertThread.stack_size()));
}

}  // namespace

void setup() {
    console::begin();
    watchdog::begin(app::kWatchdogTimeoutS);

    const uint32_t now = millis();
    for (TaskWatch &watch : watches) {
        watch.lastChangeMs = now;
    }

    samplerThread.start(app::samplerTask);
    processingThread.start(app::processingTask);
    alertThread.start(app::alertTask);
}

void loop() {
    delay(app::kSupervisorPeriodMs);

    if (allTasksAlive(millis())) {
        watchdog::feed();
    }

    console::pollCommands();
    if (console::takeStatusRequest()) {
        printStatus();
    }
    if (console::takeHangRequest()) {
        // Self-test: stop feeding on purpose and let the watchdog reset the chip.
        console::print("WATCHDOG TEST: supervisor hung, reset expected in %lu s\n",
                       static_cast<unsigned long>(app::kWatchdogTimeoutS));
        while (true) {
        }
    }
}
