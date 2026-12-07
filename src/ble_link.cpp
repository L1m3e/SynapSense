#include "ble_link.h"

#include <ArduinoBLE.h>

#include "app_config.h"

namespace {

BLEService alertService(app::kBleServiceUuid);
BLEStringCharacteristic alertText(app::kBleAlertUuid, BLERead | BLENotify, app::kBleAlertTextLength);
BLEByteCharacteristic command(app::kBleCommandUuid, BLEWrite);
BLEDescriptor alertTextName("2901", "Seizure alert status");
BLEDescriptor commandName("2901", "Write 01 to dismiss");

// Standard Battery Service, so phone apps show the level without any setup.
BLEService batteryService("180F");
BLEUnsignedCharCharacteristic batteryLevel("2A19", BLERead | BLENotify);

}  // namespace

bool BleLink::begin() {
    if (!BLE.begin()) {
        return false;
    }
    BLE.setLocalName(app::kBleDeviceName);
    BLE.setDeviceName(app::kBleDeviceName);
    BLE.setAdvertisedService(alertService);

    alertText.addDescriptor(alertTextName);
    command.addDescriptor(commandName);
    alertService.addCharacteristic(alertText);
    alertService.addCharacteristic(command);
    batteryService.addCharacteristic(batteryLevel);
    BLE.addService(alertService);
    BLE.addService(batteryService);

    alertText.writeValue("MONITORING");
    batteryLevel.writeValue(100);

    // A slow advertising interval is enough for a phone to find the wearable
    // and keeps the radio off most of the time.
    BLE.setAdvertisingInterval(app::kBleAdvertisingInterval);
    return BLE.advertise();
}

void BleLink::poll() {
    BLE.poll();
}

bool BleLink::endIfDisconnected() {
    BLE.stopAdvertise();
    BLE.poll();
    if (BLE.connected()) {
        BLE.advertise();
        return false;
    }
    BLE.end();
    return true;
}

bool BleLink::connected() {
    return BLE.connected();
}

void BleLink::setAlertText(const char *text) {
    alertText.writeValue(text);
}

void BleLink::setBatteryPercent(uint8_t percent) {
    batteryLevel.writeValue(percent);
}

bool BleLink::takeAcknowledge() {
    if (!command.written()) {
        return false;
    }
    return command.value() == app::kBleCommandAcknowledge;
}
