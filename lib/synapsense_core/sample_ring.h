#pragma once

#include <cstddef>
#include <cstdint>

#include "detector_config.h"
#include "imu_sample.h"

namespace synapsense {

// Fixed-size circular buffer holding the most recent analysis window.
// It is not thread safe on its own: the firmware guards it with a mutex.
class SampleRing {
public:
    static constexpr size_t kCapacity = config::kWindowSamples;

    void push(const RawSample &sample) {
        samples_[writeIndex_] = sample;
        writeIndex_ = (writeIndex_ + 1) % kCapacity;
        totalCount_++;
    }

    // Number of samples pushed since start-up.
    uint32_t totalCount() const { return totalCount_; }

    bool isFull() const { return totalCount_ >= kCapacity; }

    // Invalidate old data without allocating a second 3 KB buffer on the stack.
    void clear() { writeIndex_ = 0; totalCount_ = 0; }

    // Copies the last kCapacity samples, oldest first, into `out`.
    // Returns false until the buffer has filled once.
    bool copyLatest(RawSample *out) const {
        if (!isFull()) {
            return false;
        }
        for (size_t i = 0; i < kCapacity; i++) {
            out[i] = samples_[(writeIndex_ + i) % kCapacity];
        }
        return true;
    }

private:
    RawSample samples_[kCapacity] = {};
    size_t writeIndex_ = 0;
    uint32_t totalCount_ = 0;
};

}  // namespace synapsense
