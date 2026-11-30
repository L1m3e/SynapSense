#pragma once

// Entry points of the three application threads (producer -> consumer chain):
//
//   samplerTask     IMU data-ready interrupt -> read sample -> rolling window
//   processingTask  every hop: window -> features -> staged detector -> events
//   alertTask       events -> LED pattern and BLE notification
namespace app {

void samplerTask();
void processingTask();
void alertTask();

}  // namespace app
