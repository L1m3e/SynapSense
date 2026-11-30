#pragma once

#include <cstdint>

// Hardware watchdog of the nRF52840, driven at register level. Once started it
// cannot be stopped: if the firmware stops feeding it, the chip resets.
namespace watchdog {

void begin(uint32_t timeoutSeconds);
void feed();
bool wasResetByWatchdog();  // true if the previous run ended in a watchdog reset

}  // namespace watchdog
