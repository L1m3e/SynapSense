#pragma once

#include <cstdint>

// Battery voltage through the on-board divider (enabled by pulling P0.14 low).
class Battery {
public:
    void begin();
    uint16_t readMillivolts();
    static uint8_t percentFromMillivolts(uint16_t millivolts);
};
