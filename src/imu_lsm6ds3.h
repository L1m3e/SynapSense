#pragma once

#include <cstddef>
#include <cstdint>

#include "imu_sample.h"

// Register-level driver for the on-board LSM6DS3TR-C (same register map as
// the LSM6DSL from Recitation 6), on the board's internal I2C bus.
class ImuLsm6ds3 {
public:
    // Powers the sensor, checks its identity and configures 52 Hz sampling with
    // a data-ready pulse on INT1. Safe to call again to recover from a fault.
    bool begin();

    // Reads one synchronized gyro + accel sample (a single 12-byte burst).
    bool read(synapsense::RawSample &out);

    // Stops gyro and DRDY; 12.5 Hz +/-2 g accel with latched wake-up on INT1.
    // Only the sampler owns this driver and may call these functions.
    bool armMotionWake(uint8_t threshold);
    void endBus();

    uint8_t whoAmI() const { return whoAmI_; }

private:
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t startReg, uint8_t *buffer, size_t len);
    void powerCycle();

    uint8_t whoAmI_ = 0;
    bool busStarted_ = false;
};
