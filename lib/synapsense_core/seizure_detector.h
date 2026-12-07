#pragma once

#include <cstdint>

#include "movement_features.h"

namespace synapsense {

// Stages of the detector. A generalized tonic-clonic seizure is expected to
// walk through them in order; ordinary movement drops out early.
enum class DetectorState : uint8_t {
    Monitoring = 0,  // nothing unusual
    Suspect,         // candidate: convulsion-like movement seen, not yet persistent
    PreAlert,        // local warning: it persists; holding still cancels it
    Alert,           // confirmed: the notification is sent
    Recovery,        // movement ended; cool-down, watching whether the wearer moves
    Fault,           // sensor problem, reported separately from seizures
};

const char *stateName(DetectorState state);

// Result of feeding one window to the detector.
struct DetectorOutput {
    DetectorState state;
    DetectorState previousState;
    bool stateChanged;
    uint8_t score;            // this window, 0-100
    uint8_t confidence;       // current event, 0-100
    uint8_t eventId;          // number of confirmed alerts since start-up
    uint16_t eventDurationS;  // time since the first suspicious window
    float clonicPeakHz;       // jerk frequency of this window
    bool tonicPrecursor;      // stiffening tremor was seen just before the jerking
    bool stillAfterEvent;     // set once when Recovery ends: the wearer never moved
    bool acknowledged;        // the wearer dismissed this event
};

// Rule-based staged detector: a per-window score plus a finite state machine
// that demands persistence, uses hysteresis and enforces a cool-down.
class SeizureDetector {
public:
    // Call once per hop with the newest window. `sensorFault` forces the Fault state.
    DetectorOutput update(const WindowFeatures &features, bool sensorFault);

    // The wearer dismissed the warning/alert (takes effect on the next update).
    void acknowledge() { ackPending_ = true; }

    DetectorState state() const { return state_; }

    // 0-100: how convulsion-like one window is. Public so tools can inspect it.
    static uint8_t scoreWindow(const WindowFeatures &features);

private:
    void trackTonicPhase(const WindowFeatures &features, bool strong);
    void startEpisode(uint8_t score);
    void addEvidence(uint8_t score);
    void endEpisode();
    uint8_t confidence() const;

    DetectorState state_ = DetectorState::Monitoring;
    bool ackPending_ = false;
    bool acknowledged_ = false;

    // Current episode (from the first strong window to the end of the alert).
    uint16_t episodeHops_ = 0;
    uint8_t strongHops_ = 0;
    uint8_t quietHops_ = 0;
    uint32_t scoreSum_ = 0;
    uint16_t scoreCount_ = 0;
    bool tonicPrecursor_ = false;
    uint8_t eventId_ = 0;

    // Recovery stage.
    uint16_t recoveryHops_ = 0;
    uint16_t stillHops_ = 0;

    // Tonic-phase tracker.
    uint8_t tonicRunHops_ = 0;
    uint16_t hopsSinceTonic_ = 0xFFFF;
};

}  // namespace synapsense
