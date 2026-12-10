/*
 * SynapSense - tunable parameters of the signal-processing chain.
 *
 * Everything that might need retuning after looking at recorded data lives
 * in this one file. The code in this library is hardware independent, so the
 * same detector runs on the board and in the PC unit tests / replay tool.
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace synapsense {
namespace config {

// ---- Sampling and windowing -------------------------------------------------
// Convulsive movement is below ~10 Hz, so the IMU's 52 Hz output data rate
// satisfies Nyquist with margin while keeping power and CPU load low.
//
// 52 Hz is only the nominal rate. The sensor on our board delivers about 54
// samples per second: 53.9 Hz in the status printout, 54.1 Hz in the recordings
// in data/. Every frequency and duration in the firmware is derived from this
// constant, so it holds the measured rate. Another board's sensor may differ by
// a few percent; the serial command `s` prints the rate it measures.
constexpr float kSampleRateHz = 53.9f;
constexpr size_t kWindowSamples = 256;  // 4.75 s analysis window; must be a power of two
constexpr size_t kHopSamples = 64;      // a new window every 1.19 s (75 % overlap)
constexpr float kHopSeconds = kHopSamples / kSampleRateHz;
constexpr float kBinHz = kSampleRateHz / kWindowSamples;  // 0.21 Hz per FFT bin

// ---- Sensor scaling (must match the IMU full-scale settings) ----------------
constexpr float kAccelGPerLsb = 0.488e-3f;  // +/-16 g: vigorous shaking clipped at +/-8 g
constexpr float kGyroDpsPerLsb = 70.0e-3f;  // +/-2000 dps
constexpr int16_t kSaturationCounts = 32700;

// ---- Frequency bands --------------------------------------------------------
// The limits fall on FFT bins 13-39 (clonic) and 40-98 (tonic), the bins the
// thresholds below were tuned with. They depend on kSampleRateHz: after changing
// either, replay the recordings with tools/analyze.py. The lower clonic limit is
// the sensitive one, because clapping (about 2.5 Hz) lies just beneath it.
constexpr float kAcMinHz = 0.4f;           // below this is posture drift, not movement
constexpr float kClonicBandLowHz = 2.6f;   // rhythmic jerking of the clonic phase
constexpr float kClonicBandHighHz = 8.3f;
constexpr float kTonicBandLowHz = 8.3f;    // fine tremor of a stiffened limb
constexpr float kTonicBandHighHz = 20.7f;
constexpr size_t kPeakHalfWidthBins = 2;   // main-lobe half width of the Hann window

// ---- Window score: each feature ramps from 0 at "lo" to 1 at "hi" -----------
// The score of a window is 100 x the weakest feature (a fuzzy AND), so a single
// loud feature can never raise an alarm on its own. A window counts as evidence
// at kTriggerScore, i.e. 60 % of the way up each ramp.
//
// The ramps were placed from wrist recordings (data/, 2026-11-30) so that the
// 60 % point lies between the strongest everyday activity and the weakest
// simulated seizure:
//                         everyday max              weakest shake   60 % point
//   accel band RMS        0.54 g  (tooth brushing)  0.62 g          0.48 g
//   gyro band RMS         52 dps  (tooth brushing)  82 dps          63 dps
//   band ratio (weaker)   0.73    (clapping)        0.90            0.76
// Brushing is rhythmic and in-band, so it is rejected by amplitude (mainly
// rotation); clapping and hand washing are large but mix in slow arm movement,
// so they are rejected by the band ratio.
constexpr float kAccelBandRmsLoG = 0.30f;
constexpr float kAccelBandRmsHiG = 0.60f;
constexpr float kGyroBandRmsLoDps = 30.0f;
constexpr float kGyroBandRmsHiDps = 85.0f;
// Share of the gross movement (everything below the top of the clonic band)
// that is at clonic frequencies rather than slow arm movement. Power above the
// band is left out on purpose: sharp jerks put a lot of energy into harmonics.
constexpr float kBandRatioLo = 0.58f;
constexpr float kBandRatioHi = 0.88f;
constexpr float kRhythmicityLo = 0.30f;
constexpr float kRhythmicityHi = 0.55f;
// Continuity: the window is cut into hop-sized segments; a segment is "active"
// when it contains this much movement. A window only scores high when the
// movement fills all of it, so a short burst cannot look like a long one.
constexpr float kActiveSegmentRmsG = 0.10f;
constexpr float kActiveFractionLo = 0.50f;
constexpr float kActiveFractionHi = 1.00f;

// ---- State machine ----------------------------------------------------------
constexpr uint8_t kTriggerScore = 60;  // a window this strong counts as evidence
constexpr uint8_t kResetScore = 30;    // a window this weak counts as quiet (hysteresis)
constexpr uint8_t kSuspectStrongHops = 3;   // strong windows before the local warning
constexpr uint8_t kAlertStrongHops = 7;     // strong windows before the alert is sent
constexpr uint8_t kQuietHopsToCancel = 2;   // quiet windows that cancel a warning
constexpr uint8_t kQuietHopsToEnd = 3;      // quiet windows that end an alert
constexpr uint16_t kEpisodeTimeoutHops = 25;  // ~30 s to escalate, otherwise drop
constexpr uint16_t kCooldownHops = 24;        // ~30 s recovery before re-arming

// ---- Tonic precursor (supporting evidence only, never required) -------------
constexpr float kTonicMinRmsG = 0.03f;
constexpr float kTonicMinRatio = 0.50f;
constexpr uint8_t kTonicMinHops = 2;        // ~2.5 s of stiffening tremor
constexpr uint16_t kTonicLookbackHops = 8;  // must end within ~10 s of the jerking
constexpr uint8_t kTonicConfidenceBonus = 10;

// ---- Recovery stage ---------------------------------------------------------
constexpr float kStillRmsG = 0.03f;         // below this the wrist is not moving
constexpr float kStillFractionForFlag = 0.7f;

}  // namespace config
}  // namespace synapsense
