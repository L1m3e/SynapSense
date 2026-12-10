#pragma once

#include <cstddef>
#include <cstdint>

#include "detector_config.h"
#include "imu_sample.h"

namespace synapsense {

// Everything the detector knows about one 4.75 s window.
struct WindowFeatures {
    // Time domain
    float accelRmsG;         // RMS of all movement, gravity removed
    float accelPeakToPeakG;  // swing of |acceleration| inside the window
    float gyroRmsDps;
    float activeFraction;       // share of the window's segments that contain movement
    uint16_t saturatedSamples;  // samples where a sensor axis clipped

    // Frequency domain, accelerometer
    float accelBandRmsG;    // RMS inside the clonic band
    float accelBandRatio;   // clonic-band power / gross movement power (0.4 Hz to top of band)
    float accelTonicRmsG;   // RMS inside the tonic (fine tremor) band
    float accelTonicRatio;
    float accelDominantHz;  // strongest frequency overall
    float clonicPeakHz;     // strongest frequency inside the clonic band
    float rhythmicity;      // share of clonic-band power at that peak and its 2nd harmonic

    // Frequency domain, gyroscope
    float gyroBandRmsDps;
    float gyroBandRatio;
    float gyroDominantHz;
};

// Turns a window of raw samples into WindowFeatures.
//
// For each sensor the three axes are transformed separately and their power
// spectra are added. That sum does not depend on how the wrist is oriented,
// and unlike the spectrum of the vector magnitude it keeps a 4 Hz shake at
// 4 Hz (taking the magnitude first would fold it to 8 Hz).
class FeatureExtractor {
public:
    FeatureExtractor();

    void compute(const RawSample *window, WindowFeatures &out);

private:
    static constexpr size_t kN = config::kWindowSamples;
    static constexpr size_t kSpectrumBins = kN / 2;

    // Adds one axis' power spectrum to `power`; returns that axis' variance.
    float addAxisSpectrum(const RawSample *window, bool gyro, int axis, float unitsPerLsb, float *power);

    float hann_[kN];
    float hannPowerNorm_;  // scales |X[k]|^2 so that the bins sum to the signal variance
    float re_[kN];
    float im_[kN];
    float accelPower_[kSpectrumBins];
    float gyroPower_[kSpectrumBins];

    size_t acMinBin_;
    size_t clonicLowBin_;
    size_t clonicHighBin_;
    size_t tonicLowBin_;
    size_t tonicHighBin_;
};

}  // namespace synapsense
