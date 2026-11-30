#pragma once

#include <cstdint>

namespace synapsense {

// One synchronized IMU reading in raw sensor counts. Raw counts are stored
// (12 bytes per sample) and only converted to g / dps when features are
// computed, which halves the RAM needed for the rolling window.
struct RawSample {
    int16_t accel[3];
    int16_t gyro[3];
};

}  // namespace synapsense
