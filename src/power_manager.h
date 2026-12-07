#pragma once

#include <atomic>
#include <cstdint>

namespace power {
// Alert requests; sampler and processing acknowledge only after parking safely.
extern std::atomic<bool> requested;
extern std::atomic<bool> samplerArmed;
extern std::atomic<bool> samplerParked;
extern std::atomic<bool> samplerFailed;
extern std::atomic<bool> processingParked;
extern std::atomic<bool> enabled;
extern std::atomic<bool> pendingEvent;
extern std::atomic<uint32_t> lastMotionMs;
extern std::atomic<uint32_t> lastSampleMs;
extern std::atomic<uint32_t> lastResultMs;

bool usbPresent();
bool motionWakeAsserted();
// Call only after both worker acknowledgements and BLE/LED shutdown.
[[noreturn]] void systemOff();
}  // namespace power
