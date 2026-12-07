#include "movement_features.h"

#include <cmath>

#include "fft.h"

namespace synapsense {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kMinPower = 1e-12f;  // avoids dividing by zero on a perfectly still signal

float sumBins(const float *power, size_t first, size_t last) {
    float sum = 0.0f;
    for (size_t k = first; k <= last; k++) {
        sum += power[k];
    }
    return sum;
}

size_t peakBin(const float *power, size_t first, size_t last) {
    size_t best = first;
    for (size_t k = first + 1; k <= last; k++) {
        if (power[k] > power[best]) {
            best = k;
        }
    }
    return best;
}

int16_t rawValue(const RawSample &s, bool gyro, int axis) {
    return gyro ? s.gyro[axis] : s.accel[axis];
}

}  // namespace

FeatureExtractor::FeatureExtractor() {
    float sumSquares = 0.0f;
    for (size_t n = 0; n < kN; n++) {
        hann_[n] = 0.5f - 0.5f * cosf(kTwoPi * static_cast<float>(n) / static_cast<float>(kN));
        sumSquares += hann_[n] * hann_[n];
    }
    // One-sided spectrum (factor 2), normalized for FFT length and window loss.
    hannPowerNorm_ = 2.0f / (static_cast<float>(kN) * sumSquares);

    acMinBin_ = static_cast<size_t>(ceilf(config::kAcMinHz / config::kBinHz));
    clonicLowBin_ = static_cast<size_t>(ceilf(config::kClonicBandLowHz / config::kBinHz));
    clonicHighBin_ = static_cast<size_t>(floorf(config::kClonicBandHighHz / config::kBinHz));
    tonicLowBin_ = clonicHighBin_ + 1;
    tonicHighBin_ = static_cast<size_t>(floorf(config::kTonicBandHighHz / config::kBinHz));
}

float FeatureExtractor::addAxisSpectrum(const RawSample *window, bool gyro, int axis, float unitsPerLsb,
                                        float *power) {
    // Removing the mean takes out gravity (accelerometer) and the zero-rate
    // offset (gyroscope) without needing a separate calibration step.
    float mean = 0.0f;
    for (size_t n = 0; n < kN; n++) {
        mean += static_cast<float>(rawValue(window[n], gyro, axis));
    }
    mean /= static_cast<float>(kN);

    float variance = 0.0f;
    for (size_t n = 0; n < kN; n++) {
        const float x = (static_cast<float>(rawValue(window[n], gyro, axis)) - mean) * unitsPerLsb;
        variance += x * x;
        re_[n] = x * hann_[n];  // Hann window limits spectral leakage
        im_[n] = 0.0f;
    }
    variance /= static_cast<float>(kN);

    fftRadix2(re_, im_, kN);
    for (size_t k = 0; k < kSpectrumBins; k++) {
        power[k] += hannPowerNorm_ * (re_[k] * re_[k] + im_[k] * im_[k]);
    }
    return variance;
}

void FeatureExtractor::compute(const RawSample *window, WindowFeatures &out) {
    out = WindowFeatures{};
    for (size_t k = 0; k < kSpectrumBins; k++) {
        accelPower_[k] = 0.0f;
        gyroPower_[k] = 0.0f;
    }

    float accelVariance = 0.0f;
    float gyroVariance = 0.0f;
    for (int axis = 0; axis < 3; axis++) {
        accelVariance += addAxisSpectrum(window, false, axis, config::kAccelGPerLsb, accelPower_);
        gyroVariance += addAxisSpectrum(window, true, axis, config::kGyroDpsPerLsb, gyroPower_);
    }
    out.accelRmsG = sqrtf(accelVariance);
    out.gyroRmsDps = sqrtf(gyroVariance);

    // Magnitude swing and clipped samples.
    float minMagnitude = 1e9f;
    float maxMagnitude = 0.0f;
    for (size_t n = 0; n < kN; n++) {
        float sumSquares = 0.0f;
        bool saturated = false;
        for (int axis = 0; axis < 3; axis++) {
            const float a = static_cast<float>(window[n].accel[axis]) * config::kAccelGPerLsb;
            sumSquares += a * a;
            saturated = saturated || window[n].accel[axis] >= config::kSaturationCounts ||
                        window[n].accel[axis] <= -config::kSaturationCounts ||
                        window[n].gyro[axis] >= config::kSaturationCounts ||
                        window[n].gyro[axis] <= -config::kSaturationCounts;
        }
        const float magnitude = sqrtf(sumSquares);
        minMagnitude = magnitude < minMagnitude ? magnitude : minMagnitude;
        maxMagnitude = magnitude > maxMagnitude ? magnitude : maxMagnitude;
        if (saturated) {
            out.saturatedSamples++;
        }
    }
    out.accelPeakToPeakG = maxMagnitude - minMagnitude;

    // Continuity: how many hop-sized segments of the window contain movement.
    const size_t segmentLength = config::kHopSamples;
    const size_t segmentCount = kN / segmentLength;
    const float activeVariance = config::kActiveSegmentRmsG * config::kActiveSegmentRmsG;
    size_t activeSegments = 0;
    for (size_t segment = 0; segment < segmentCount; segment++) {
        float variance = 0.0f;
        for (int axis = 0; axis < 3; axis++) {
            float sum = 0.0f;
            float sumSquares = 0.0f;
            for (size_t n = segment * segmentLength; n < (segment + 1) * segmentLength; n++) {
                const float a = static_cast<float>(window[n].accel[axis]) * config::kAccelGPerLsb;
                sum += a;
                sumSquares += a * a;
            }
            const float mean = sum / static_cast<float>(segmentLength);
            variance += sumSquares / static_cast<float>(segmentLength) - mean * mean;
        }
        if (variance >= activeVariance) {
            activeSegments++;
        }
    }
    out.activeFraction = static_cast<float>(activeSegments) / static_cast<float>(segmentCount);

    // Accelerometer spectrum.
    const size_t lastBin = kSpectrumBins - 1;
    const float accelAc = sumBins(accelPower_, acMinBin_, lastBin) + kMinPower;
    const float accelClonic = sumBins(accelPower_, clonicLowBin_, clonicHighBin_);
    const float accelTonic = sumBins(accelPower_, tonicLowBin_, tonicHighBin_);
    const float accelGross = sumBins(accelPower_, acMinBin_, clonicHighBin_) + kMinPower;
    out.accelBandRmsG = sqrtf(accelClonic);
    out.accelBandRatio = accelClonic / accelGross;
    out.accelTonicRmsG = sqrtf(accelTonic);
    out.accelTonicRatio = accelTonic / accelAc;
    out.accelDominantHz = static_cast<float>(peakBin(accelPower_, acMinBin_, lastBin)) * config::kBinHz;

    // Rhythmicity: how much of the clonic-band power sits in one spectral line
    // (plus its second harmonic, which sharp jerks always produce).
    const size_t peak = peakBin(accelPower_, clonicLowBin_, clonicHighBin_);
    const size_t half = config::kPeakHalfWidthBins;
    const size_t lobeLow = peak >= clonicLowBin_ + half ? peak - half : clonicLowBin_;
    const size_t lobeHigh = peak + half <= clonicHighBin_ ? peak + half : clonicHighBin_;
    float linePower = sumBins(accelPower_, lobeLow, lobeHigh);
    const size_t harmonic = 2 * peak;
    if (harmonic <= clonicHighBin_ + half && harmonic - half > lobeHigh) {
        const size_t harmonicHigh = harmonic + half <= clonicHighBin_ ? harmonic + half : clonicHighBin_;
        linePower += sumBins(accelPower_, harmonic - half, harmonicHigh);
    }
    out.clonicPeakHz = static_cast<float>(peak) * config::kBinHz;
    out.rhythmicity = linePower / (accelClonic + kMinPower);

    // Gyroscope spectrum.
    const float gyroGross = sumBins(gyroPower_, acMinBin_, clonicHighBin_) + kMinPower;
    const float gyroClonic = sumBins(gyroPower_, clonicLowBin_, clonicHighBin_);
    out.gyroBandRmsDps = sqrtf(gyroClonic);
    out.gyroBandRatio = gyroClonic / gyroGross;
    out.gyroDominantHz = static_cast<float>(peakBin(gyroPower_, acMinBin_, lastBin)) * config::kBinHz;
}

}  // namespace synapsense
