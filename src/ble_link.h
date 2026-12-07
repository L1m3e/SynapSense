#pragma once

#include <cstdint>

// Bluetooth Low Energy peripheral. The phone (central) connects with a generic
// app such as nRF Connect and subscribes to the alert characteristic.
//
// ArduinoBLE is not thread safe: every method here must be called from the
// alert thread only.
class BleLink {
public:
    bool begin();
    void poll();
    bool connected();
    bool endIfDisconnected();  // true: stopped; next start is a full MCU restart

    // Updates the alert text; subscribed phones receive it as a notification.
    void setAlertText(const char *text);
    void setBatteryPercent(uint8_t percent);

    // True once after the phone wrote the "dismiss" command.
    bool takeAcknowledge();
};
