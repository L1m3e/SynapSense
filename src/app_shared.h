/*
 * Objects shared between the threads. Every item says who writes it and how
 * it is protected, because shared data is where real-time bugs come from.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "mbed.h"

#include "movement_features.h"
#include "sample_ring.h"
#include "seizure_detector.h"

namespace app {

// ---- Rolling data window: sampler writes, processing reads ------------------
// Protected by a mutex. Mbed mutexes use priority inheritance, so the
// high-priority sampler is never stuck behind a medium-priority thread while
// the low-priority processing thread holds the lock (priority inversion).
class SampleStore {
public:
    // Returns the number of samples stored so far.
    uint32_t push(const synapsense::RawSample &sample);
    // Copies the newest full window, oldest sample first. False until it has filled once.
    bool copyLatest(synapsense::RawSample *out, uint32_t &totalCount);
    void clear();  // discard a window spanning an aborted sleep preparation

private:
    rtos::Mutex mutex_;
    synapsense::SampleRing ring_;
};

extern SampleStore sampleStore;

// Sampler -> processing: "a new hop of samples is ready" (binary semaphore).
extern rtos::Semaphore hopReady;

// ---- Detector results: processing produces, alert consumes ------------------
struct AlertMessage {
    synapsense::DetectorOutput output;
};
extern rtos::Mail<AlertMessage, 8> alertMail;

// Alert -> processing: the phone dismissed the current event.
extern std::atomic<bool> acknowledgeRequested;

// Sampler -> everyone: the IMU is not delivering valid data.
extern std::atomic<bool> imuFault;

// ---- Statistics --------------------------------------------------------------
// Each field has exactly one writer. A 32-bit load or store is a single
// instruction on the Cortex-M4, so readers never see a half-written value.
struct Stats {
    // sampler
    volatile uint32_t samplerBeats;
    volatile uint32_t samples;
    volatile uint32_t missedSamples;
    volatile uint32_t i2cErrors;
    volatile uint32_t dataReadyTimeouts;
    volatile uint32_t imuRecoveries;
    volatile uint32_t sampleRateMilliHz;
    volatile uint32_t samplerMaxUs;
    // processing
    volatile uint32_t processingBeats;
    volatile uint32_t hops;
    volatile uint32_t skippedHops;
    volatile uint32_t computeLastUs;
    volatile uint32_t computeMaxUs;
    volatile uint32_t droppedAlerts;
    // alert
    volatile uint32_t alertBeats;
    volatile uint32_t alertBusyLastUs;  // CPU time of one pass of the alert loop
    volatile uint32_t alertBusyMaxUs;
    volatile uint32_t notifications;
    volatile uint32_t batteryMv;
    volatile uint32_t batteryPercent;
    volatile bool bleReady;
    volatile bool bleConnected;
};
extern Stats stats;

// Latest window result, for the status print-out. Guarded by its own mutex.
struct Latest {
    synapsense::WindowFeatures features;
    synapsense::DetectorOutput output;
};
void publishLatest(const Latest &latest);
Latest readLatest();

}  // namespace app
