#include "console.h"

#include <Arduino.h>
#include <atomic>
#include <cstdarg>
#include <cstdio>

#include "mbed.h"
#include "power_manager.h"

namespace console {

namespace {

rtos::Mutex serialMutex;
std::atomic<bool> rawStream(false);
std::atomic<bool> featureStream(false);
std::atomic<bool> statusRequested(false);
std::atomic<bool> snapshotRequested(false);
std::atomic<bool> hangRequested(false);

const uint32_t kBaudRate = 115200;
const size_t kLineLength = 192;

}  // namespace

void begin() {
    Serial.begin(kBaudRate);
}

void print(const char *format, ...) {
    if (!Serial) {
        return;  // no terminal: skip instead of blocking a real-time thread
    }
    char line[kLineLength];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof(line), format, args);
    va_end(args);

    serialMutex.lock();
    Serial.print(line);
    serialMutex.unlock();
}

void pollCommands() {
    while (Serial && Serial.available() > 0) {
        switch (Serial.read()) {
            case 'R': rawStream = true; break;
            case 'r': rawStream = false; break;
            case 'F': featureStream = true; break;
            case 'f': featureStream = false; break;
            case 's': statusRequested = true; break;
            case 'e': snapshotRequested = true; break;
            case 'W': hangRequested = true; break;
            case 'p': power::enabled = false; break;
            case 'P': power::enabled = true; break;
            default: break;
        }
    }
}

bool rawStreamEnabled() { return rawStream; }
bool featureStreamEnabled() { return featureStream; }
bool takeStatusRequest() { return statusRequested.exchange(false); }
bool takeSnapshotRequest() { return snapshotRequested.exchange(false); }
bool takeHangRequest() { return hangRequested.exchange(false); }

}  // namespace console
