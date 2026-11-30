#include "watchdog.h"

#include "nrf.h"

namespace watchdog {

namespace {

const uint32_t kWatchdogClockHz = 32768;  // the watchdog counts the 32.768 kHz clock
bool resetByWatchdog = false;

}  // namespace

void begin(uint32_t timeoutSeconds) {
    // The reset-reason flags are sticky, so read them once and clear them.
    resetByWatchdog = (NRF_POWER->RESETREAS & POWER_RESETREAS_DOG_Msk) != 0;
    NRF_POWER->RESETREAS = 0xFFFFFFFFUL;

    // Keep counting while the CPU sleeps (a hang can happen in sleep too), but
    // pause while a debugger has the CPU halted.
    NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                      (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV = timeoutSeconds * kWatchdogClockHz - 1;
    NRF_WDT->RREN = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
}

void feed() {
    NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

bool wasResetByWatchdog() {
    return resetByWatchdog;
}

}  // namespace watchdog
