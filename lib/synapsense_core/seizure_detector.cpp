#include "seizure_detector.h"

#include "detector_config.h"

namespace synapsense {

namespace {

float ramp(float value, float lo, float hi) {
    if (value <= lo) {
        return 0.0f;
    }
    if (value >= hi) {
        return 1.0f;
    }
    return (value - lo) / (hi - lo);
}

float weakest(float a, float b) {
    return a < b ? a : b;
}

}  // namespace

const char *stateName(DetectorState state) {
    switch (state) {
        case DetectorState::Monitoring: return "MONITORING";
        case DetectorState::Suspect:    return "SUSPECT";
        case DetectorState::PreAlert:   return "PRE-ALERT";
        case DetectorState::Alert:      return "ALERT";
        case DetectorState::Recovery:   return "RECOVERY";
        case DetectorState::Fault:      return "FAULT";
    }
    return "?";
}

uint8_t SeizureDetector::scoreWindow(const WindowFeatures &f) {
    // Multi-feature confirmation: the movement must be strong enough, mostly
    // inside the clonic band, rhythmic, continuous across the whole window, and
    // present in rotation as well as in linear acceleration. Walking and running fail the gyro test because the
    // arm swings at half the step rate, below the clonic band.
    float score = ramp(f.accelBandRmsG, config::kAccelBandRmsLoG, config::kAccelBandRmsHiG);
    score = weakest(score, ramp(f.accelBandRatio, config::kBandRatioLo, config::kBandRatioHi));
    score = weakest(score, ramp(f.gyroBandRmsDps, config::kGyroBandRmsLoDps, config::kGyroBandRmsHiDps));
    score = weakest(score, ramp(f.gyroBandRatio, config::kBandRatioLo, config::kBandRatioHi));
    score = weakest(score, ramp(f.rhythmicity, config::kRhythmicityLo, config::kRhythmicityHi));
    score = weakest(score, ramp(f.activeFraction, config::kActiveFractionLo, config::kActiveFractionHi));
    return static_cast<uint8_t>(score * 100.0f + 0.5f);
}

void SeizureDetector::trackTonicPhase(const WindowFeatures &f, bool strong) {
    if (hopsSinceTonic_ < 0xFFFF) {
        hopsSinceTonic_++;
    }
    const bool tonicLike = !strong && f.accelTonicRmsG >= config::kTonicMinRmsG &&
                           f.accelTonicRatio >= config::kTonicMinRatio;
    if (!tonicLike) {
        tonicRunHops_ = 0;
        return;
    }
    if (tonicRunHops_ < 0xFF) {
        tonicRunHops_++;
    }
    if (tonicRunHops_ >= config::kTonicMinHops) {
        hopsSinceTonic_ = 0;
    }
}

void SeizureDetector::startEpisode(uint8_t score) {
    state_ = DetectorState::Suspect;
    episodeHops_ = 1;
    strongHops_ = 1;
    quietHops_ = 0;
    scoreSum_ = score;
    scoreCount_ = 1;
    acknowledged_ = false;
    // Staging: stiffening that ended shortly before the jerking supports the
    // tonic -> clonic sequence. It raises confidence but is never required.
    tonicPrecursor_ = hopsSinceTonic_ <= config::kTonicLookbackHops;
}

void SeizureDetector::addEvidence(uint8_t score) {
    scoreSum_ += score;
    scoreCount_++;
}

void SeizureDetector::endEpisode() {
    state_ = DetectorState::Monitoring;
    episodeHops_ = 0;
    strongHops_ = 0;
    quietHops_ = 0;
    scoreSum_ = 0;
    scoreCount_ = 0;
    tonicPrecursor_ = false;
    recoveryHops_ = 0;
    stillHops_ = 0;
}

uint8_t SeizureDetector::confidence() const {
    if (scoreCount_ == 0) {
        return 0;
    }
    uint32_t value = scoreSum_ / scoreCount_;
    if (tonicPrecursor_) {
        value += config::kTonicConfidenceBonus;
    }
    return static_cast<uint8_t>(value > 100 ? 100 : value);
}

DetectorOutput SeizureDetector::update(const WindowFeatures &f, bool sensorFault) {
    const DetectorState before = state_;
    const uint8_t score = sensorFault ? 0 : scoreWindow(f);
    const bool strong = score >= config::kTriggerScore;  // evidence for a convulsion
    const bool quiet = score < config::kResetScore;      // evidence against (hysteresis gap between)
    bool stillAfterEvent = false;

    if (!sensorFault) {
        trackTonicPhase(f, strong);
    }

    // A dismissal moves any active warning/alert into an acknowledged cool-down.
    if (ackPending_) {
        ackPending_ = false;
        if (state_ == DetectorState::PreAlert || state_ == DetectorState::Alert ||
            state_ == DetectorState::Recovery) {
            state_ = DetectorState::Recovery;
            acknowledged_ = true;
            recoveryHops_ = 0;
            stillHops_ = 0;
        }
    }

    if (sensorFault) {
        if (state_ != DetectorState::Fault) {
            endEpisode();
            state_ = DetectorState::Fault;
        }
    } else {
        switch (state_) {
            case DetectorState::Fault:
                endEpisode();  // sensor is back: start clean
                break;

            case DetectorState::Monitoring:
                if (strong) {
                    startEpisode(score);
                }
                break;

            case DetectorState::Suspect:
            case DetectorState::PreAlert:
                episodeHops_++;
                if (strong) {
                    strongHops_++;
                    quietHops_ = 0;
                    addEvidence(score);
                } else if (quiet) {
                    quietHops_++;
                } else {
                    quietHops_ = 0;
                    addEvidence(score);
                }

                if (quietHops_ >= config::kQuietHopsToCancel || episodeHops_ > config::kEpisodeTimeoutHops) {
                    endEpisode();  // movement stopped or never became convincing
                } else if (state_ == DetectorState::Suspect && strongHops_ >= config::kSuspectStrongHops) {
                    state_ = DetectorState::PreAlert;
                } else if (state_ == DetectorState::PreAlert && strongHops_ >= config::kAlertStrongHops) {
                    state_ = DetectorState::Alert;
                    eventId_++;
                }
                break;

            case DetectorState::Alert:
                episodeHops_++;
                if (quiet) {
                    quietHops_++;
                } else {
                    quietHops_ = 0;
                    addEvidence(score);
                }
                if (quietHops_ >= config::kQuietHopsToEnd) {
                    state_ = DetectorState::Recovery;
                    recoveryHops_ = 0;
                    stillHops_ = 0;
                }
                break;

            case DetectorState::Recovery:
                recoveryHops_++;
                if (f.accelRmsG < config::kStillRmsG) {
                    stillHops_++;
                }
                if (strong && !acknowledged_) {
                    // Jerking resumed: still the same event, so no new alert.
                    state_ = DetectorState::Alert;
                    episodeHops_ += recoveryHops_;
                    quietHops_ = 0;
                    addEvidence(score);
                } else if (recoveryHops_ >= config::kCooldownHops) {
                    stillAfterEvent = !acknowledged_ &&
                                      stillHops_ >= config::kStillFractionForFlag * recoveryHops_;
                    endEpisode();
                }
                break;
        }
    }

    DetectorOutput out{};
    out.state = state_;
    out.previousState = before;
    out.stateChanged = state_ != before;
    out.score = score;
    out.confidence = confidence();
    out.eventId = eventId_;
    out.eventDurationS = static_cast<uint16_t>(episodeHops_ * config::kHopSeconds + 0.5f);
    out.clonicPeakHz = f.clonicPeakHz;
    out.tonicPrecursor = tonicPrecursor_;
    out.stillAfterEvent = stillAfterEvent;
    out.acknowledged = acknowledged_;
    return out;
}

}  // namespace synapsense
