/*
 * Unit tests for the hardware-independent part of SynapSense.
 * Run on the PC with:  pio test -e native
 */
#include <unity.h>

#include <cmath>
#include <functional>
#include <vector>

#include "fft.h"
#include "idle_policy.h"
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

// A 1 g tone in FFT bin 20 (4.2 Hz) on `accelAxis` and a 200 dps tone on `gyroAxis`.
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
    const float toneHz = 20.0f * config::kBinHz;  // the tone sits in bin 20, whatever the sample rate
    TEST_ASSERT_FLOAT_WITHIN(0.11f, toneHz, f.clonicPeakHz);
    TEST_ASSERT_FLOAT_WITHIN(0.11f, toneHz, f.gyroDominantHz);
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

// Idle policy uses simulated time, including the 49-day millis() rollover.
void test_sleep_requires_quiet_and_permission_for_full_timeout() {
    IdleGate gate;
    TEST_ASSERT_FALSE(gate.update(100, true, 100, 100, 30000));
    TEST_ASSERT_FALSE(gate.update(30099, true, 100, 30099, 30000));
    TEST_ASSERT_TRUE(gate.update(30100, true, 100, 30100, 30000));
    // A movement between alert-task polls must restart the motion timeout.
    TEST_ASSERT_FALSE(gate.update(30200, true, 30150, 30200, 30000));
    TEST_ASSERT_TRUE(gate.update(60150, true, 30150, 60150, 30000));
}

void test_usb_connection_fault_or_event_inhibitor_restarts_idle_time() {
    IdleGate gate;
    gate.update(0, true, 0, 0, 30000);
    // allowed=false represents each veto (USB, BLE, active detector state, fault, disabled).
    TEST_ASSERT_FALSE(gate.update(30000, false, 0, 30000, 30000));
    TEST_ASSERT_FALSE(gate.update(30001, true, 0, 30001, 30000));
    TEST_ASSERT_FALSE(gate.update(59999, true, 0, 59999, 30000));
    TEST_ASSERT_TRUE(gate.update(60000, true, 0, 60000, 30000));
}

void test_missing_samples_prevent_sleep_even_if_motion_timestamp_is_old() {
    IdleGate gate;
    gate.update(0, true, 0, 0, 30000);
    TEST_ASSERT_FALSE(gate.update(30000, true, 0, 29000, 30000));
    TEST_ASSERT_FALSE(gate.update(31000, true, 0, 31000, 30000));
    TEST_ASSERT_TRUE(gate.update(60000, true, 0, 60000, 30000));
}

void test_idle_gate_survives_millis_rollover_and_cancel() {
    IdleGate gate;
    const uint32_t start = UINT32_MAX - 15000;
    gate.update(start, true, start, start, 30000);
    const uint32_t end = start + 30000;
    TEST_ASSERT_TRUE(gate.update(end, true, start, end, 30000));
    gate.reset(end);
    TEST_ASSERT_FALSE(gate.update(end + 1, true, start, end + 1, 30000));
}

void test_motion_tracker_ignores_constant_gravity_in_any_orientation() {
    for (int axis = 0; axis < 3; ++axis) {
        IdleMotionTracker tracker;
        RawSample s{};
        s.accel[axis] = static_cast<int16_t>(1.0f / config::kAccelGPerLsb);
        for (uint32_t t = 100; t <= 40000; t += 19) tracker.observe(s, t, 0.04f, 8.0f);
        TEST_ASSERT_EQUAL_UINT32(100, tracker.lastMotionMs());
    }
}

void test_small_motion_and_rotation_keep_board_awake() {
    IdleMotionTracker tracker;
    RawSample s{};
    s.accel[2] = 2049;
    tracker.observe(s, 100, 0.04f, 8.0f);
    s.accel[0] = 110;  // ~54 mg, far below the event classifier threshold
    tracker.observe(s, 119, 0.04f, 8.0f);
    TEST_ASSERT_EQUAL_UINT32(119, tracker.lastMotionMs());
    s.accel[0] = 0;
    s.gyro[0] = 130;  // 9.1 dps
    tracker.observe(s, 138, 0.04f, 8.0f);
    TEST_ASSERT_EQUAL_UINT32(138, tracker.lastMotionMs());
}

void test_sample_gap_restarts_motion_timer() {
    IdleMotionTracker tracker;
    RawSample s{};
    s.accel[2] = 2049;
    tracker.observe(s, 100, 0.04f, 8.0f);
    tracker.observe(s, 401, 0.04f, 8.0f);
    TEST_ASSERT_EQUAL_UINT32(401, tracker.lastMotionMs());
}

void test_ring_clear_requires_an_entire_new_window() {
    static SampleRing ring;
    static RawSample window[SampleRing::kCapacity];
    RawSample s{};
    for (size_t i = 0; i < SampleRing::kCapacity; ++i) ring.push(s);
    TEST_ASSERT_TRUE(ring.copyLatest(window));
    ring.clear();
    TEST_ASSERT_EQUAL_UINT32(0, ring.totalCount());
    s.accel[0] = 123;
    for (size_t i = 0; i < SampleRing::kCapacity - 1; ++i) ring.push(s);
    TEST_ASSERT_FALSE(ring.copyLatest(window));
    ring.push(s);
    TEST_ASSERT_TRUE(ring.copyLatest(window));
    TEST_ASSERT_EQUAL_INT16(123, window[0].accel[0]);
    TEST_ASSERT_EQUAL_INT16(123, window[SampleRing::kCapacity - 1].accel[0]);
}

void test_active_detector_states_always_block_sleep() {
    const DetectorState blocked[] = {DetectorState::Suspect, DetectorState::PreAlert,
                                    DetectorState::Alert, DetectorState::Recovery, DetectorState::Fault};
    for (DetectorState state : blocked) {
        TEST_ASSERT_FALSE(detectorAllowsIdleSleep(state, false, false));
        TEST_ASSERT_FALSE(detectorAllowsIdleSleep(state, true, false));
        TEST_ASSERT_FALSE(detectorAllowsIdleSleep(state, true, true));
    }
    TEST_ASSERT_TRUE(detectorAllowsIdleSleep(DetectorState::Monitoring, true, false));
    TEST_ASSERT_FALSE(detectorAllowsIdleSleep(DetectorState::Monitoring, true, true));
    TEST_ASSERT_TRUE(detectorAllowsIdleSleep(DetectorState::Monitoring, false, true));
}

void test_completed_unacknowledged_alert_can_sleep_after_recovery_and_idle_delay() {
    // Reproduce: connected demo triggers ALERT, phone disconnects, wearer rests,
    // no acknowledgement is sent. Completed event must not block sleep forever.
    const Trace trace = run({{synth::rest(), 10.0f}, {synth::shaking(), 20.0f}, {synth::rest(), 100.0f}});
    TEST_ASSERT_TRUE(trace.reached(DetectorState::Alert));
    IdleGate gate;
    bool pending = false;
    bool canSleep = false;
    bool sawRecovery = false;
    uint32_t monitoringMs = 0;
    uint32_t lastMotion = 0;
    for (size_t i = 0; i < trace.states.size(); ++i) {
        const DetectorState state = trace.states[i];
        const uint32_t now = static_cast<uint32_t>(trace.times[i] * 1000);
        if (state == DetectorState::Alert) pending = true;
        if (state == DetectorState::Recovery) sawRecovery = true;
        if (now < 30000) lastMotion = now;
        const bool disconnected = pending;
        const bool allowed = disconnected && detectorAllowsIdleSleep(state, pending, false);
        const bool result = gate.update(now, allowed, lastMotion, now, 30000);
        if (sawRecovery && state == DetectorState::Monitoring && monitoringMs == 0) monitoringMs = now;
        if (result) {
            TEST_ASSERT_TRUE(pending);
            TEST_ASSERT_EQUAL(DetectorState::Monitoring, state);
            TEST_ASSERT_TRUE(sawRecovery);
            TEST_ASSERT_TRUE(now + 1300 >= monitoringMs + 30000);  // hop-sized observation interval
            canSleep = true;
        }
    }
    TEST_ASSERT_TRUE(canSleep);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_active_detector_states_always_block_sleep);
    RUN_TEST(test_completed_unacknowledged_alert_can_sleep_after_recovery_and_idle_delay);
    RUN_TEST(test_sleep_requires_quiet_and_permission_for_full_timeout);
    RUN_TEST(test_usb_connection_fault_or_event_inhibitor_restarts_idle_time);
    RUN_TEST(test_missing_samples_prevent_sleep_even_if_motion_timestamp_is_old);
    RUN_TEST(test_idle_gate_survives_millis_rollover_and_cancel);
    RUN_TEST(test_motion_tracker_ignores_constant_gravity_in_any_orientation);
    RUN_TEST(test_small_motion_and_rotation_keep_board_awake);
    RUN_TEST(test_sample_gap_restarts_motion_timer);
    RUN_TEST(test_ring_clear_requires_an_entire_new_window);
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
