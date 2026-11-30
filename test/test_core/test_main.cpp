/*
 * Unit tests for the hardware-independent part of SynapSense.
 * Run on the PC with:  pio test -e native
 */
#include <unity.h>

#include <cmath>
#include <functional>
#include <vector>

#include "fft.h"
#include "offline_pipeline.h"
#include "signal_synth.h"

using namespace synapsense;

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// Scenario runner: plays a list of activities through the full pipeline.
// ---------------------------------------------------------------------------
namespace {

struct Segment {
    synth::Activity activity;
    float seconds;
};

struct Trace {
    std::vector<DetectorState> states;  // one entry per hop
    std::vector<float> times;           // time of each hop, seconds
    DetectorOutput last{};
    uint8_t maxConfidence = 0;
    bool sawTonicPrecursor = false;
    bool sawStillAfterEvent = false;

    bool reached(DetectorState state) const {
        for (DetectorState s : states) {
            if (s == state) return true;
        }
        return false;
    }
    float firstTime(DetectorState state) const {
        for (size_t i = 0; i < states.size(); i++) {
            if (states[i] == state) return times[i];
        }
        return -1.0f;
    }
};

using Hook = std::function<void(OfflinePipeline &, float)>;

Trace run(const std::vector<Segment> &segments, const Hook &hook = nullptr) {
    static OfflinePipeline pipeline;
    pipeline = OfflinePipeline();
    synth::Generator generator;
    Trace trace;
    float time = 0.0f;
    for (const Segment &segment : segments) {
        generator.startSegment();
        const size_t count = static_cast<size_t>(segment.seconds * config::kSampleRateHz);
        for (size_t i = 0; i < count; i++) {
            const RawSample sample =
                generator.next(segment.activity, static_cast<float>(i) / count, segment.seconds);
            time += 1.0f / config::kSampleRateHz;
            if (!pipeline.push(sample)) {
                continue;
            }
            const DetectorOutput &out = pipeline.output();
            trace.states.push_back(out.state);
            trace.times.push_back(time);
            trace.last = out;
            if (out.confidence > trace.maxConfidence) trace.maxConfidence = out.confidence;
            trace.sawTonicPrecursor = trace.sawTonicPrecursor || out.tonicPrecursor;
            trace.sawStillAfterEvent = trace.sawStillAfterEvent || out.stillAfterEvent;
            if (hook) hook(pipeline, time);
        }
    }
    return trace;
}

}  // namespace

// ---------------------------------------------------------------------------
// FFT
// ---------------------------------------------------------------------------
void test_fft_matches_direct_dft() {
    const size_t n = 256;
    static float re[256], im[256], input[256];
    uint32_t seed = 7;
    for (size_t i = 0; i < n; i++) {
        seed = seed * 1664525u + 1013904223u;
        input[i] = static_cast<float>((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f;
        re[i] = input[i];
        im[i] = 0.0f;
    }
    fftRadix2(re, im, n);
    for (size_t k = 0; k < n; k += 13) {  // spot-check bins against the definition
        double sumRe = 0.0, sumIm = 0.0;
        for (size_t i = 0; i < n; i++) {
            const double angle = -2.0 * M_PI * static_cast<double>(k * i) / n;
            sumRe += input[i] * cos(angle);
            sumIm += input[i] * sin(angle);
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, static_cast<float>(sumRe), re[k]);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, static_cast<float>(sumIm), im[k]);
    }
}

void test_fft_sine_lands_in_its_bin() {
    const size_t n = 256;
    static float re[256], im[256];
    for (size_t i = 0; i < n; i++) {
        re[i] = 3.0f * sinf(2.0f * static_cast<float>(M_PI) * 20.0f * i / n);
        im[i] = 0.0f;
    }
    fftRadix2(re, im, n);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f * n / 2.0f, sqrtf(re[20] * re[20] + im[20] * im[20]));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, sqrtf(re[21] * re[21] + im[21] * im[21]));
}

// ---------------------------------------------------------------------------
// Ring buffer
// ---------------------------------------------------------------------------
void test_ring_returns_latest_window_oldest_first() {
    static SampleRing ring;
    static RawSample window[SampleRing::kCapacity];
    TEST_ASSERT_FALSE(ring.copyLatest(window));
    const int total = static_cast<int>(SampleRing::kCapacity) + 100;  // forces a wrap-around
    for (int i = 0; i < total; i++) {
        RawSample s{};
        s.accel[0] = static_cast<int16_t>(i);
        ring.push(s);
    }
    TEST_ASSERT_TRUE(ring.copyLatest(window));
    TEST_ASSERT_EQUAL_INT16(100, window[0].accel[0]);
    TEST_ASSERT_EQUAL_INT16(total - 1, window[SampleRing::kCapacity - 1].accel[0]);
    TEST_ASSERT_EQUAL_UINT32(total, ring.totalCount());
}

// ---------------------------------------------------------------------------
// Features
// ---------------------------------------------------------------------------
namespace {

// A 1 g, 4.06 Hz (bin 20) tone on `accelAxis` and a 200 dps tone on `gyroAxis`.
void fillTone(RawSample *window, int accelAxis, int gyroAxis) {
    for (size_t n = 0; n < config::kWindowSamples; n++) {
        const float s = sinf(2.0f * static_cast<float>(M_PI) * 20.0f * n / config::kWindowSamples);
        window[n] = RawSample{};
        window[n].accel[2] = static_cast<int16_t>(1.0f / config::kAccelGPerLsb);  // gravity
        window[n].accel[accelAxis] += static_cast<int16_t>(s / config::kAccelGPerLsb);
        window[n].gyro[gyroAxis] = static_cast<int16_t>((200.0f * s + 3.0f) / config::kGyroDpsPerLsb);
    }
}

}  // namespace

void test_features_of_a_pure_tone() {
    static FeatureExtractor extractor;
    static RawSample window[config::kWindowSamples];
    WindowFeatures f{};
    fillTone(window, 0, 1);
    extractor.compute(window, f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.707f, f.accelRmsG);      // gravity must not count
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.707f, f.accelBandRmsG);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 141.4f, f.gyroBandRmsDps);  // gyro offset must not count
    TEST_ASSERT_TRUE(f.accelBandRatio > 0.95f);
    TEST_ASSERT_TRUE(f.gyroBandRatio > 0.95f);
    TEST_ASSERT_TRUE(f.rhythmicity > 0.95f);
    TEST_ASSERT_FLOAT_WITHIN(0.11f, 4.06f, f.clonicPeakHz);
    TEST_ASSERT_FLOAT_WITHIN(0.11f, 4.06f, f.gyroDominantHz);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, f.activeFraction);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.414f, f.accelPeakToPeakG);  // |a| swings between 1 g and sqrt(2) g
    TEST_ASSERT_EQUAL_UINT16(0, f.saturatedSamples);
    TEST_ASSERT_TRUE(SeizureDetector::scoreWindow(f) >= 95);
}

void test_features_do_not_depend_on_wrist_orientation() {
    static FeatureExtractor extractor;
    static RawSample window[config::kWindowSamples];
    WindowFeatures a{}, b{};
    fillTone(window, 0, 1);
    extractor.compute(window, a);
    fillTone(window, 1, 2);
    extractor.compute(window, b);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, a.accelBandRmsG, b.accelBandRmsG);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, a.gyroBandRmsDps, b.gyroBandRmsDps);
}

// ---------------------------------------------------------------------------
// Detector: activities that must NOT raise an alert
// ---------------------------------------------------------------------------
void test_rest_stays_in_monitoring() {
    const Trace t = run({{synth::rest(), 60.0f}});
    TEST_ASSERT_FALSE(t.reached(DetectorState::Suspect));
    TEST_ASSERT_EQUAL_UINT8(0, t.last.eventId);
}

void test_walking_is_rejected() {
    const Trace t = run({{synth::rest(), 5.0f}, {synth::walking(), 120.0f}});
    TEST_ASSERT_FALSE(t.reached(DetectorState::PreAlert));
    TEST_ASSERT_EQUAL_UINT8(0, t.last.eventId);
}

void test_running_is_rejected() {
    const Trace t = run({{synth::rest(), 5.0f}, {synth::running(), 120.0f}});
    TEST_ASSERT_FALSE(t.reached(DetectorState::PreAlert));
    TEST_ASSERT_EQUAL_UINT8(0, t.last.eventId);
}

void test_short_shake_never_alerts() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::shaking(), 4.0f}, {synth::rest(), 40.0f}});
    TEST_ASSERT_FALSE(t.reached(DetectorState::Alert));
    TEST_ASSERT_EQUAL(DetectorState::Monitoring, t.last.state);
}

void test_warning_is_cancelled_by_holding_still() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::shaking(), 8.5f}, {synth::rest(), 40.0f}});
    TEST_ASSERT_TRUE(t.reached(DetectorState::PreAlert));
    TEST_ASSERT_FALSE(t.reached(DetectorState::Alert));
    TEST_ASSERT_EQUAL(DetectorState::Monitoring, t.last.state);
    TEST_ASSERT_EQUAL_UINT8(0, t.last.eventId);
}

// ---------------------------------------------------------------------------
// Detector: events that MUST raise an alert
// ---------------------------------------------------------------------------
void test_sustained_shaking_walks_through_all_stages() {
    const float onset = 10.0f;
    const Trace t = run({{synth::rest(), onset}, {synth::shaking(), 30.0f}, {synth::rest(), 60.0f}});
    const float suspect = t.firstTime(DetectorState::Suspect);
    const float preAlert = t.firstTime(DetectorState::PreAlert);
    const float alert = t.firstTime(DetectorState::Alert);
    const float recovery = t.firstTime(DetectorState::Recovery);
    TEST_ASSERT_TRUE(suspect > onset);
    TEST_ASSERT_TRUE(preAlert > suspect);  // stages happen in order
    TEST_ASSERT_TRUE(alert > preAlert);
    TEST_ASSERT_TRUE(recovery > alert);
    TEST_ASSERT_TRUE(alert - onset > 8.0f);   // not before ~10 s of continuous movement
    TEST_ASSERT_TRUE(alert - onset < 16.0f);  // but soon enough to be useful
    TEST_ASSERT_EQUAL(DetectorState::Monitoring, t.last.state);
    TEST_ASSERT_EQUAL_UINT8(1, t.last.eventId);
    TEST_ASSERT_TRUE(t.maxConfidence >= config::kTriggerScore);
    TEST_ASSERT_FALSE(t.sawTonicPrecursor);
    TEST_ASSERT_TRUE(t.sawStillAfterEvent);  // synthetic wearer lies still afterwards
}

void test_tonic_then_clonic_sequence_is_recognized() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::tonic(), 8.0f}, {synth::clonic(), 30.0f},
                         {synth::rest(), 60.0f}});
    TEST_ASSERT_TRUE(t.reached(DetectorState::Alert));
    TEST_ASSERT_TRUE(t.sawTonicPrecursor);
    TEST_ASSERT_EQUAL_UINT8(1, t.last.eventId);
}

void test_tonic_tremor_alone_does_not_alert() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::tonic(), 60.0f}});
    TEST_ASSERT_FALSE(t.reached(DetectorState::Suspect));
}

void test_one_event_gives_one_alert_even_with_a_pause() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::shaking(), 20.0f}, {synth::rest(), 7.0f},
                         {synth::shaking(), 20.0f}, {synth::rest(), 60.0f}});
    TEST_ASSERT_TRUE(t.reached(DetectorState::Recovery));
    TEST_ASSERT_EQUAL_UINT8(1, t.last.eventId);
}

void test_separate_events_give_separate_alerts() {
    const Trace t = run({{synth::rest(), 10.0f}, {synth::shaking(), 20.0f}, {synth::rest(), 60.0f},
                         {synth::shaking(), 20.0f}, {synth::rest(), 60.0f}});
    TEST_ASSERT_EQUAL_UINT8(2, t.last.eventId);
}

void test_acknowledge_silences_the_event() {
    bool acknowledged = false;
    // The shaking goes on for ~20 s after the dismissal, all inside the cool-down.
    const Trace t = run({{synth::rest(), 10.0f}, {synth::shaking(), 35.0f}, {synth::rest(), 40.0f}},
                        [&](OfflinePipeline &pipeline, float) {
                            if (!acknowledged && pipeline.output().state == DetectorState::Alert) {
                                pipeline.detector().acknowledge();
                                acknowledged = true;
                            }
                        });
    TEST_ASSERT_TRUE(acknowledged);
    TEST_ASSERT_EQUAL_UINT8(1, t.last.eventId);  // the continued shaking did not re-alert
    TEST_ASSERT_FALSE(t.sawStillAfterEvent);
}

void test_sensor_fault_is_its_own_state() {
    SeizureDetector detector;
    WindowFeatures f{};
    DetectorOutput out = detector.update(f, true);
    TEST_ASSERT_EQUAL(DetectorState::Fault, out.state);
    TEST_ASSERT_TRUE(out.stateChanged);
    out = detector.update(f, false);
    TEST_ASSERT_EQUAL(DetectorState::Monitoring, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.eventId);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_fft_matches_direct_dft);
    RUN_TEST(test_fft_sine_lands_in_its_bin);
    RUN_TEST(test_ring_returns_latest_window_oldest_first);
    RUN_TEST(test_features_of_a_pure_tone);
    RUN_TEST(test_features_do_not_depend_on_wrist_orientation);
    RUN_TEST(test_rest_stays_in_monitoring);
    RUN_TEST(test_walking_is_rejected);
    RUN_TEST(test_running_is_rejected);
    RUN_TEST(test_short_shake_never_alerts);
    RUN_TEST(test_warning_is_cancelled_by_holding_still);
    RUN_TEST(test_sustained_shaking_walks_through_all_stages);
    RUN_TEST(test_tonic_then_clonic_sequence_is_recognized);
    RUN_TEST(test_tonic_tremor_alone_does_not_alert);
    RUN_TEST(test_one_event_gives_one_alert_even_with_a_pause);
    RUN_TEST(test_separate_events_give_separate_alerts);
    RUN_TEST(test_acknowledge_silences_the_event);
    RUN_TEST(test_sensor_fault_is_its_own_state);
    return UNITY_END();
}
