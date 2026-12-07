#include <Arduino.h>

#include "mbed.h"

#include "app_config.h"
#include "app_shared.h"
#include "console.h"
#include "detector_config.h"
#include "imu_lsm6ds3.h"
#include "idle_policy.h"
#include "power_manager.h"
#include "tasks.h"

namespace app {

namespace {

ImuLsm6ds3 imu;

// The interrupt handler only signals; all bus traffic happens in the thread.
rtos::Semaphore dataReady(0, 1);
volatile uint32_t dataReadyCount = 0;  // written only by the ISR

void onDataReady() {
    dataReadyCount = dataReadyCount + 1;
    dataReady.release();
}

const uint32_t kRateWindowSamples = 520;  // measure the real sample rate over ~10 s

}  // namespace

void samplerTask() {
    // The IMU raises INT1 once per sample. Sampling is therefore timed by the
    // sensor itself: no polling, no drift between two clocks, and the CPU
    // sleeps between samples.
    static mbed::InterruptIn dataReadyPin(digitalPinToPinName(PIN_LSM6DS3TR_C_INT1), PullDown);
    dataReadyPin.rise(&onDataReady);

    if (!imu.begin()) {
        imuFault = true;
        console::print("IMU init failed (WHO_AM_I=0x%02X)\n", imu.whoAmI());
    }

    uint32_t handledCount = dataReadyCount;
    uint8_t consecutiveFailures = 0;
    uint32_t rateWindowStart = millis();
    uint32_t rateWindowCount = 0;
    synapsense::IdleMotionTracker motion;

    while (true) {
        if (power::requested.load()) {
            // Single I2C owner: no other thread changes sensor registers.
            power::samplerParked = true;
            // First park the consumer. A cancelled request must never let it
            // process a window while the sensor changes scale or stops.
            while (!power::processingParked && power::requested) {
                stats.samplerBeats = stats.samplerBeats + 1;
                rtos::ThisThread::sleep_for(std::chrono::milliseconds(10));
            }
            if (!power::requested) {
                power::samplerParked = false;
                continue;
            }
            dataReadyPin.rise(nullptr);
            const bool armed = imu.armMotionWake(kWakeThreshold);
            imu.endBus();
            power::samplerFailed = !armed;
            power::samplerArmed = armed;
            while (power::requested.load()) {
                stats.samplerBeats = stats.samplerBeats + 1;
                rtos::ThisThread::sleep_for(std::chrono::milliseconds(20));
            }
            // A late USB/phone connection, motion, or failed register write
            // aborted preparation. Restore sampling and drop the discontinuity.
            power::samplerArmed = false;
            power::samplerFailed = false;
            sampleStore.clear();
            while (dataReady.try_acquire()) {}
            handledCount = dataReadyCount;
            dataReadyPin.rise(&onDataReady);
            imuFault = !imu.begin();
            consecutiveFailures = 0;
            motion = synapsense::IdleMotionTracker();
            power::lastMotionMs = millis();
            rateWindowStart = millis();
            rateWindowCount = 0;
            power::samplerParked = false;
            continue;
        }
        bool sampleOk = false;
        if (dataReady.try_acquire_for(kDataReadyTimeout)) {
            const uint32_t startUs = micros();

            // If the ISR fired more than once since the last read, samples were lost.
            const uint32_t count = dataReadyCount;
            if (count - handledCount > 1) {
                stats.missedSamples = stats.missedSamples + (count - handledCount - 1);
            }
            handledCount = count;

            synapsense::RawSample sample;
            sampleOk = imu.read(sample);
            if (sampleOk) {
                const uint32_t sampleMs = millis();
                motion.observe(sample, sampleMs, kIdleAccelLimitG, kIdleGyroLimitDps);
                power::lastMotionMs = motion.lastMotionMs();
                power::lastSampleMs = sampleMs;
                const uint32_t total = sampleStore.push(sample);
                stats.samples = total;
                if (total % synapsense::config::kHopSamples == 0) {
                    hopReady.release();  // wake the processing thread
                }
                if (++rateWindowCount == kRateWindowSamples) {
                    const uint32_t now = millis();
                    stats.sampleRateMilliHz = kRateWindowSamples * 1000000UL / (now - rateWindowStart);
                    rateWindowStart = now;
                    rateWindowCount = 0;
                }
            } else {
                stats.i2cErrors = stats.i2cErrors + 1;
            }

            const uint32_t elapsedUs = micros() - startUs;
            if (elapsedUs > stats.samplerMaxUs) {
                stats.samplerMaxUs = elapsedUs;
            }
        } else {
            stats.dataReadyTimeouts = stats.dataReadyTimeouts + 1;
        }

        if (sampleOk) {
            consecutiveFailures = 0;
            imuFault = false;
        } else if (++consecutiveFailures >= kFailuresBeforeFault) {
            // Sensor-quality check: report the fault and try to bring the IMU back.
            imuFault = true;
            consecutiveFailures = 0;
            stats.imuRecoveries = stats.imuRecoveries + 1;
            imu.begin();
            motion = synapsense::IdleMotionTracker();
            power::lastMotionMs = millis();
            rateWindowStart = millis();
            rateWindowCount = 0;
        }

        stats.samplerBeats = stats.samplerBeats + 1;
    }
}

}  // namespace app
