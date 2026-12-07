/*
 * SynapSense - hardware and RTOS settings of the firmware.
 * (Detector thresholds live in lib/synapsense_core/detector_config.h.)
 */
#pragma once

#include <chrono>
#include <cstdint>

#include "cmsis_os2.h"

namespace app {

// ---- Threads ----------------------------------------------------------------
// Priorities follow rate-monotonic scheduling: the shorter the period of a
// task, the higher its priority.
//   sampler     every 19 ms   (one IMU sample)        -> highest
//   alert       every 100 ms  (BLE housekeeping, LED) -> middle
//   processing  every 1.23 s  (FFT + classifier)      -> lowest
constexpr osPriority_t kSamplerPriority = osPriorityHigh;
constexpr osPriority_t kAlertPriority = osPriorityNormal;
constexpr osPriority_t kProcessingPriority = osPriorityBelowNormal;
constexpr uint32_t kSamplerStackBytes = 3072;
constexpr uint32_t kProcessingStackBytes = 4096;
constexpr uint32_t kAlertStackBytes = 8192;

// ---- Sampling ---------------------------------------------------------------
constexpr std::chrono::milliseconds kDataReadyTimeout{100};  // 5 missed sample periods
constexpr uint8_t kFailuresBeforeFault = 5;                  // consecutive bad samples
constexpr std::chrono::milliseconds kHopTimeout{3000};       // no new window for this long = fault

// ---- Alert task -------------------------------------------------------------
constexpr std::chrono::milliseconds kAlertLoopPeriod{100};
constexpr uint32_t kBatteryPeriodMs = 30000;

// ---- Disconnected, motionless battery operation -----------------------------
constexpr bool kAutoSleepEnabled = true;
// Default: completed alerts do not require a phone acknowledgement to sleep.
constexpr bool kRequireEventAcknowledgementBeforeSleep = false;
constexpr uint32_t kIdleSleepMs = 30000;   // continuous quiet AND no inhibitors
constexpr float kIdleAccelLimitG = 0.04f; // per-axis change relative to slow gravity estimate
constexpr float kIdleGyroLimitDps = 8.0f;
constexpr uint8_t kWakeThreshold = 2;     // +/-2 g / 64: 2 = 62.5 mg slope threshold
constexpr uint32_t kSleepPrepareTimeoutMs = 4000;

// ---- Supervisor / watchdog --------------------------------------------------
constexpr uint32_t kWatchdogTimeoutS = 8;
constexpr uint32_t kSupervisorPeriodMs = 500;
constexpr uint32_t kSamplerStaleMs = 1500;
constexpr uint32_t kProcessingStaleMs = 6000;
constexpr uint32_t kAlertStaleMs = 5000;

// ---- Bluetooth Low Energy ---------------------------------------------------
constexpr char kBleDeviceName[] = "SynapSense";
constexpr char kBleServiceUuid[] = "7e5a0001-3c1d-4f6b-9a2e-5d1c0f2b6a10";
constexpr char kBleAlertUuid[] = "7e5a0002-3c1d-4f6b-9a2e-5d1c0f2b6a10";    // read + notify, text
constexpr char kBleCommandUuid[] = "7e5a0003-3c1d-4f6b-9a2e-5d1c0f2b6a10";  // write 0x01 = dismiss
constexpr uint8_t kBleAlertTextLength = 20;      // fits the default ATT MTU of 23
constexpr uint16_t kBleAdvertisingInterval = 800;  // x 0.625 ms = 500 ms, saves power
constexpr uint8_t kBleCommandAcknowledge = 0x01;

// ---- Battery (LiPo read through the on-board 1 M / 510 k divider) -----------
constexpr uint32_t kAdcReferenceMv = 2400;
constexpr uint32_t kAdcFullScale = 4096;
constexpr uint32_t kDividerTopKohm = 1000;
constexpr uint32_t kDividerBottomKohm = 510;

}  // namespace app
