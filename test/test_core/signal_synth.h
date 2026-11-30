/*
 * Synthetic wrist signals for the detector unit tests.
 *
 * Each activity is a sum of sine "tones" on the accelerometer and gyroscope,
 * plus gravity, a gyro zero-rate offset and a little noise. They are crude
 * models, good for checking the logic of the detector; the thresholds
 * themselves are tuned on recorded data.
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "detector_config.h"
#include "imu_sample.h"

namespace synth {

struct Tone {
    float hz;
    float amplitude;  // g for the accelerometer, dps for the gyroscope
    int axis;
    float hzEnd = -1.0f;  // >= 0: sweep linearly from hz to hzEnd over the segment
};

struct Activity {
    std::vector<Tone> accel;
    std::vector<Tone> gyro;
};

inline Activity rest() { return {}; }

// Step impacts near 1.9 Hz; the arm swings at half the step rate.
inline Activity walking() {
    return {{{1.9f, 0.30f, 0}, {3.8f, 0.10f, 2}, {0.95f, 0.15f, 1}}, {{0.95f, 80.0f, 1}, {1.9f, 15.0f, 0}}};
}

// Step impacts fall inside the clonic band, but the arm swing does not.
inline Activity running() {
    return {{{2.8f, 1.00f, 0}, {5.6f, 0.40f, 2}, {1.4f, 0.50f, 1}}, {{1.4f, 250.0f, 1}, {2.8f, 60.0f, 0}}};
}

// Vigorous rhythmic shaking of the wrist.
inline Activity shaking(float hz = 4.5f) {
    return {{{hz, 1.20f, 0}, {hz, 0.60f, 1}, {2.0f * hz, 0.20f, 0}}, {{hz, 300.0f, 2}, {hz, 150.0f, 0}}};
}

// Stiffened arm: small, fast tremor.
inline Activity tonic() {
    return {{{12.0f, 0.08f, 0}, {14.0f, 0.05f, 1}}, {{12.0f, 15.0f, 2}}};
}

// Clonic phase: jerks that slow down from 6 Hz to 3 Hz.
inline Activity clonic() {
    return {{{6.0f, 1.20f, 0, 3.0f}, {6.0f, 0.60f, 1, 3.0f}}, {{6.0f, 300.0f, 2, 3.0f}}};
}

class Generator {
public:
    // Produces the next sample of `activity`; `progress` is 0..1 through the segment.
    synapsense::RawSample next(const Activity &activity, float progress, float segmentSeconds) {
        const float dt = 1.0f / synapsense::config::kSampleRateHz;
        float accel[3] = {0.0f, 0.0f, 1.0f};   // gravity on z
        float gyro[3] = {0.5f, -2.0f, -1.0f};  // zero-rate offset, as measured on the real board
        addTones(activity.accel, accel, progress, segmentSeconds);
        addTones(activity.gyro, gyro, progress, segmentSeconds);
        synapsense::RawSample sample{};
        for (int axis = 0; axis < 3; axis++) {
            sample.accel[axis] = toCounts((accel[axis] + noise(0.004f)) / synapsense::config::kAccelGPerLsb);
            sample.gyro[axis] = toCounts((gyro[axis] + noise(0.3f)) / synapsense::config::kGyroDpsPerLsb);
        }
        time_ += dt;
        segmentTime_ += dt;
        return sample;
    }

    void startSegment() { segmentTime_ = 0.0f; }

private:
    void addTones(const std::vector<Tone> &tones, float *out, float progress, float segmentSeconds) {
        const float twoPi = 6.2831853f;
        for (const Tone &tone : tones) {
            float phase;
            if (tone.hzEnd >= 0.0f) {
                // Linear chirp: phase is the integral of the instantaneous frequency.
                const float t = segmentTime_;
                const float slope = (tone.hzEnd - tone.hz) / segmentSeconds;
                phase = twoPi * (tone.hz * t + 0.5f * slope * t * t);
            } else {
                phase = twoPi * tone.hz * time_;
            }
            (void)progress;
            out[tone.axis] += tone.amplitude * sinf(phase);
        }
    }

    float noise(float amplitude) {
        seed_ = seed_ * 1664525u + 1013904223u;  // deterministic LCG: tests are repeatable
        const float unit = static_cast<float>((seed_ >> 8) & 0xFFFF) / 32768.0f - 1.0f;
        return unit * amplitude;
    }

    static int16_t toCounts(float value) {
        if (value > 32767.0f) return 32767;
        if (value < -32768.0f) return -32768;
        return static_cast<int16_t>(lroundf(value));
    }

    float time_ = 0.0f;
    float segmentTime_ = 0.0f;
    uint32_t seed_ = 12345u;
};

}  // namespace synth
