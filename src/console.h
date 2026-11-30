#pragma once

// Debug console on the USB serial port. Several threads print, so the port is
// guarded by a mutex. Nothing is sent (and nothing blocks) when no terminal is
// attached, which is the normal case when the wearable runs from its battery.
namespace console {

void begin();

// printf-style output. Note: this printf has no floating-point support.
void print(const char *format, ...) __attribute__((format(printf, 1, 2)));

// Reads pending key presses and updates the switches below. Main thread only.
//   R / r = raw sample stream on / off      s = status report
//   F / f = feature stream on / off         e = data window of the last alert
//   W     = watchdog self-test: hang the supervisor on purpose
void pollCommands();

bool rawStreamEnabled();
bool featureStreamEnabled();
bool takeStatusRequest();
bool takeSnapshotRequest();
bool takeHangRequest();

}  // namespace console
