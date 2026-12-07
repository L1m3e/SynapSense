#include "imu_lsm6ds3.h"

#include <Arduino.h>
#include <Wire.h>

#include "nrf_gpio.h"

namespace {

// The IMU is wired to the internal bus Wire1 (SDA P0.07, SCL P0.27), not to
// the D4/D5 header pins that Wire uses.
TwoWire &bus = Wire1;

const uint8_t kI2cAddress = 0x6A;  // 7-bit address
const uint32_t kI2cClockHz = 400000;

// Registers
const uint8_t REG_DRDY_PULSE_CFG_G = 0x0B;
const uint8_t REG_INT1_CTRL = 0x0D;
const uint8_t REG_WHO_AM_I = 0x0F;
const uint8_t REG_CTRL1_XL = 0x10;
const uint8_t REG_CTRL2_G = 0x11;
const uint8_t REG_CTRL3_C = 0x12;
const uint8_t REG_CTRL4_C = 0x13;
const uint8_t REG_CTRL6_C = 0x15;
const uint8_t REG_CTRL7_G = 0x16;
const uint8_t REG_OUTX_L_G = 0x22;  // 12 output bytes: gyro X/Y/Z, then accel X/Y/Z

// Register values
const uint8_t WHO_AM_I_VALUE = 0x6A;
const uint8_t CTRL3_C_SW_RESET = 0x01;
const uint8_t CTRL3_C_BDU_IF_INC = 0x44;       // keep low/high bytes consistent; auto-increment
const uint8_t CTRL1_XL_52HZ_16G = 0x34;        // ODR 52 Hz, full scale +/-16 g
const uint8_t CTRL2_G_52HZ_2000DPS = 0x3C;     // ODR 52 Hz, full scale +/-2000 dps
const uint8_t CTRL4_C_DRDY_MASK = 0x08;        // no data-ready until the filters have settled
const uint8_t CTRL6_C_XL_LOW_POWER = 0x10;     // accelerometer high-performance mode off
const uint8_t CTRL7_G_LOW_POWER = 0x80;        // gyroscope high-performance mode off
const uint8_t DRDY_PULSED = 0x80;              // pulse on every sample (never latches)
const uint8_t INT1_DRDY_G = 0x02;              // route gyro data-ready to INT1

const uint32_t kPowerOffMs = 20;
const uint32_t kPowerUpMs = 50;  // datasheet turn-on time is 35 ms
const uint32_t kResetMs = 20;

// Output registers are little-endian: low byte first.
int16_t toInt16(uint8_t lowByte, uint8_t highByte) {
    return static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8) | lowByte);
}

}  // namespace

void ImuLsm6ds3::powerCycle() {
    // The sensor's supply pin is driven directly by GPIO P1.08, so that pin
    // needs the high-drive setting to source the supply current.
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
    nrf_gpio_cfg(digitalPinToPinName(PIN_LSM6DS3TR_C_POWER),
                 NRF_GPIO_PIN_DIR_OUTPUT,
                 NRF_GPIO_PIN_INPUT_DISCONNECT,
                 NRF_GPIO_PIN_NOPULL,
                 NRF_GPIO_PIN_H0H1,
                 NRF_GPIO_PIN_NOSENSE);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);
    delay(kPowerOffMs);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
    delay(kPowerUpMs);
}

bool ImuLsm6ds3::begin() {
    powerCycle();
    if (!busStarted_) {
        bus.begin();
        bus.setClock(kI2cClockHz);
        busStarted_ = true;
    }

    whoAmI_ = 0;
    if (!readRegisters(REG_WHO_AM_I, &whoAmI_, 1) || whoAmI_ != WHO_AM_I_VALUE) {
        return false;
    }
    if (!writeRegister(REG_CTRL3_C, CTRL3_C_SW_RESET)) {
        return false;
    }
    delay(kResetMs);

    // At 52 Hz the low-power modes cut the sensor current roughly in half;
    // their extra noise is far below the movement we are looking for.
    return writeRegister(REG_CTRL3_C, CTRL3_C_BDU_IF_INC) &&
           writeRegister(REG_CTRL4_C, CTRL4_C_DRDY_MASK) &&
           writeRegister(REG_CTRL6_C, CTRL6_C_XL_LOW_POWER) &&
           writeRegister(REG_CTRL7_G, CTRL7_G_LOW_POWER) &&
           writeRegister(REG_DRDY_PULSE_CFG_G, DRDY_PULSED) &&
           writeRegister(REG_INT1_CTRL, INT1_DRDY_G) &&
           writeRegister(REG_CTRL1_XL, CTRL1_XL_52HZ_16G) &&
           writeRegister(REG_CTRL2_G, CTRL2_G_52HZ_2000DPS);
}

bool ImuLsm6ds3::read(synapsense::RawSample &out) {
    uint8_t raw[12];
    if (!readRegisters(REG_OUTX_L_G, raw, sizeof(raw))) {
        return false;
    }
    for (int axis = 0; axis < 3; axis++) {
        out.gyro[axis] = toInt16(raw[2 * axis], raw[2 * axis + 1]);
        out.accel[axis] = toInt16(raw[6 + 2 * axis], raw[6 + 2 * axis + 1]);
    }
    return true;
}

bool ImuLsm6ds3::writeRegister(uint8_t reg, uint8_t value) {
    bus.beginTransmission(kI2cAddress);
    bus.write(reg);
    bus.write(value);
    return bus.endTransmission() == 0;
}

bool ImuLsm6ds3::armMotionWake(uint8_t threshold) {
    if (threshold == 0 || threshold > 63) return false;
    // AN5130 section 5.3: remove sample interrupts before changing the scale.
    if (!writeRegister(REG_INT1_CTRL, 0) || !writeRegister(0x5E, 0) ||
        !writeRegister(REG_CTRL2_G, 0) || !writeRegister(REG_CTRL6_C, 0x10) ||
        !writeRegister(REG_CTRL1_XL, 0x10) ||  // 12.5 Hz, +/-2 g
        !writeRegister(0x5C, 0) ||           // WAKE_UP_DUR: one sample
        !writeRegister(0x5B, threshold) ||   // WAKE_UP_THS
        !writeRegister(0x58, 0x80)) return false;  // slope, basic interrupts, no latch yet
    // Allow >2 sample periods for the scale/filter change, then discard only
    // the initial spurious interrupt. After routing, never clear the latch.
    delay(250);
    uint8_t source = 0;
    if (!readRegisters(0x1B, &source, 1) || (source & 0x08) != 0 ||
        !writeRegister(0x58, 0x81) ||
        !writeRegister(0x5E, 0x20)) return false;  // LIR; MD1_CFG.INT1_WU
    // Read back critical settings. On failure the caller restores full sampling.
    const uint8_t regs[] = {REG_INT1_CTRL, REG_CTRL1_XL, REG_CTRL2_G, 0x58, 0x5B, 0x5E};
    const uint8_t expected[] = {0, 0x10, 0, 0x81, threshold, 0x20};
    for (size_t i = 0; i < sizeof(regs); ++i) {
        uint8_t value = 0;
        if (!readRegisters(regs[i], &value, 1) || value != expected[i]) return false;
    }
    return true;
}

void ImuLsm6ds3::endBus() {
    bus.end();  // complete/free I2C before System OFF (no outstanding EasyDMA)
    busStarted_ = false;
}

// Burst read: send the start register, repeated start, then read `len` bytes.
bool ImuLsm6ds3::readRegisters(uint8_t startReg, uint8_t *buffer, size_t len) {
    bus.beginTransmission(kI2cAddress);
    bus.write(startReg);
    if (bus.endTransmission(false) != 0) {
        return false;
    }
    if (bus.requestFrom(kI2cAddress, len) != len) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        buffer[i] = static_cast<uint8_t>(bus.read());
    }
    return true;
}
