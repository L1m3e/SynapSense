#pragma once

#include <cmath>
#include <cstdint>

#include "detector_config.h"
#include "imu_sample.h"
#include "seizure_detector.h"

namespace synapsense {

inline bool detectorAllowsIdleSleep(DetectorState state, bool pendingEvent, bool requireAcknowledgement) {
    return state == DetectorState::Monitoring && (!requireAcknowledgement || !pendingEvent);
}

// Separate from the event classifier: even small non-rhythmic motion keeps us awake.
class IdleMotionTracker {
public:
    void observe(const RawSample &s, uint32_t now, float accelLimitG, float gyroLimitDps) {
        if (!ready_) {
            for (int i = 0; i < 3; ++i) gravity_[i] = s.accel[i] * config::kAccelGPerLsb;
            ready_ = true;
            lastMotionMs_ = now;
        }
        if (now - lastSampleMs_ > 250) lastMotionMs_ = now;
        for (int i = 0; i < 3; ++i) {
            const float a = s.accel[i] * config::kAccelGPerLsb;
            if (std::fabs(a - gravity_[i]) >= accelLimitG ||
                std::fabs(s.gyro[i] * config::kGyroDpsPerLsb) >= gyroLimitDps) {
                lastMotionMs_ = now;
            }
            gravity_[i] += (a - gravity_[i]) / config::kSampleRateHz;
        }
        lastSampleMs_ = now;
    }
    uint32_t lastMotionMs() const { return lastMotionMs_; }
private:
    bool ready_ = false;
    float gravity_[3] = {};
    uint32_t lastSampleMs_ = 0;
    uint32_t lastMotionMs_ = 0;
};

// Unsigned elapsed times also work across millis() wrap. No valid samples, an
// unhealthy task, USB, a connection or an active detector state inhibits sleep.
class IdleGate {
public:
    bool update(uint32_t now, bool allowed, uint32_t lastMotionMs,
                uint32_t lastSampleMs, uint32_t timeoutMs) {
        if (!started_ || !allowed || now - lastSampleMs > 250) {
            started_ = true;
            allowedSinceMs_ = now;
            return false;
        }
        return now - allowedSinceMs_ >= timeoutMs && now - lastMotionMs >= timeoutMs;
    }
    void reset(uint32_t now) { started_ = true; allowedSinceMs_ = now; }
private:
    bool started_ = false;
    uint32_t allowedSinceMs_ = 0;
};

}  // namespace synapsense
