#include "power_manager.h"

#include <Arduino.h>
#include <USB/PluggableUSBDevice.h>
#include "nrf.h"
#include "nrf_gpio.h"
#include "app_config.h"

namespace power {
std::atomic<bool> requested(false);
std::atomic<bool> samplerArmed(false);
std::atomic<bool> samplerParked(false);
std::atomic<bool> samplerFailed(false);
std::atomic<bool> processingParked(false);
std::atomic<bool> enabled(app::kAutoSleepEnabled);
std::atomic<bool> pendingEvent(false);
std::atomic<uint32_t> lastMotionMs(0);
std::atomic<uint32_t> lastSampleMs(0);
std::atomic<uint32_t> lastResultMs(0);

bool usbPresent() {
    // VBUS, not Serial/DTR: also protects an attached USB charger or closed terminal.
    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

bool motionWakeAsserted() {
    return nrf_gpio_pin_read(digitalPinToPinName(PIN_LSM6DS3TR_C_INT1)) != 0;
}

namespace {
void flashCommand(uint8_t command) {
    // Original XIAO Sense's unused onboard QSPI flash, in ordinary SPI mode.
    // Physical nRF GPIO numbers, NOT Arduino logical pin numbers.
    constexpr uint32_t cs = 25, clk = 21, mosi = 20;
    nrf_gpio_pin_clear(cs);
    delayMicroseconds(1);
    for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
        nrf_gpio_pin_write(mosi, (command & mask) != 0);
        delayMicroseconds(1);
        nrf_gpio_pin_set(clk);
        delayMicroseconds(1);
        nrf_gpio_pin_clear(clk);
    }
    nrf_gpio_pin_set(cs);
    delayMicroseconds(40);
}

void sleepUnusedFlash() {
    // No application thread uses this flash. Do not call this if a filesystem
    // or QSPI logging is added later without first closing it.
    NRF_QSPI->ENABLE = 0;
    nrf_gpio_pin_set(25);  // /CS
    nrf_gpio_pin_clear(21);
    nrf_gpio_pin_clear(20);
    nrf_gpio_pin_set(22);  // /WP
    nrf_gpio_pin_set(23);  // /HOLD
    for (uint32_t pin : {25UL, 21UL, 20UL, 22UL, 23UL}) nrf_gpio_cfg_output(pin);
    nrf_gpio_cfg_input(24, NRF_GPIO_PIN_NOPULL);  // MISO
    flashCommand(0xB9);  // deep power-down; no erase/program commands
}
}  // namespace

[[noreturn]] void systemOff() {
    PluggableUSBD().deinit();  // stop USB endpoint DMA before powering off
    sleepUnusedFlash();
    pinMode(PIN_PDM_PWR, OUTPUT);
    digitalWrite(PIN_PDM_PWR, LOW);
    pinMode(LEDG, OUTPUT);
    digitalWrite(LEDG, HIGH);
    // PIN_VBAT_ENABLE intentionally stays LOW, preserving the safe divider
    // configuration. Keep IMU power HIGH: it is our only motion wake source.
    const uint32_t wakePin = digitalPinToPinName(PIN_LSM6DS3TR_C_INT1);
    __disable_irq();
    // No GPIOTE event callback is needed in System OFF; level SENSE is retained.
    nrf_gpio_cfg_sense_input(wakePin, NRF_GPIO_PIN_NOPULL, NRF_GPIO_PIN_SENSE_HIGH);
    // Wake starts from reset, so retaining application RAM serves no purpose.
    const uint32_t twoSections = POWER_RAM_POWER_S0RETENTION_Msk | POWER_RAM_POWER_S1RETENTION_Msk;
    for (uint32_t block = 0; block < 8; ++block) NRF_POWER->RAM[block].POWERCLR = twoSections;
    NRF_POWER->RAM[8].POWERCLR = twoSections | POWER_RAM_POWER_S2RETENTION_Msk |
                               POWER_RAM_POWER_S3RETENTION_Msk | POWER_RAM_POWER_S4RETENTION_Msk |
                               POWER_RAM_POWER_S5RETENTION_Msk;
    __DSB();
    // A latched motion during shutdown must not be lost. Reboot restores the
    // complete normal configuration if late USB insertion or motion intervened.
    if (usbPresent() || motionWakeAsserted()) NVIC_SystemReset();
    NRF_POWER->SYSTEMOFF = 1;
    __DSB();
    for (;;) __WFE();  // also safe when System OFF is emulated by a debugger
}
}  // namespace power
