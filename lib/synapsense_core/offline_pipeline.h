#pragma once

#include "movement_features.h"
#include "sample_ring.h"
#include "seizure_detector.h"

namespace synapsense {

// Runs buffer -> features -> detector on one thread. The firmware splits these
// steps across two threads; the unit tests and the replay tool use this class
// so that they exercise exactly the same code on a PC.
class OfflinePipeline {
public:
    // Feeds one sample. Returns true when a hop completed and features()/output() are new.
    bool push(const RawSample &sample) {
        ring_.push(sample);
        if (!ring_.isFull() || ring_.totalCount() % config::kHopSamples != 0) {
            return false;
        }
        ring_.copyLatest(window_);
        extractor_.compute(window_, features_);
        output_ = detector_.update(features_, false);
        return true;
    }

    const WindowFeatures &features() const { return features_; }
    const DetectorOutput &output() const { return output_; }
    SeizureDetector &detector() { return detector_; }

private:
    SampleRing ring_;
    FeatureExtractor extractor_;
    SeizureDetector detector_;
    RawSample window_[config::kWindowSamples];
    WindowFeatures features_{};
    DetectorOutput output_{};
};

}  // namespace synapsense
