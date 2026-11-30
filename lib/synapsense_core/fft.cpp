#include "fft.h"

#include <cmath>

namespace synapsense {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;

float cosTable[kMaxFftSize / 2];
float sinTable[kMaxFftSize / 2];
bool tablesReady = false;

// The twiddle factors are computed once instead of calling sin/cos inside the
// butterfly loops, which is what makes the transform cheap on the Cortex-M4.
void buildTables() {
    for (size_t i = 0; i < kMaxFftSize / 2; i++) {
        const float angle = kTwoPi * static_cast<float>(i) / static_cast<float>(kMaxFftSize);
        cosTable[i] = cosf(angle);
        sinTable[i] = sinf(angle);
    }
    tablesReady = true;
}

void swapFloats(float &a, float &b) {
    const float tmp = a;
    a = b;
    b = tmp;
}

}  // namespace

void fftRadix2(float *re, float *im, size_t n) {
    if (!tablesReady) {
        buildTables();
    }

    // Reorder the input into bit-reversed order.
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            swapFloats(re[i], re[j]);
            swapFloats(im[i], im[j]);
        }
    }

    // Butterfly stages: combine blocks of 2, 4, 8, ... n points.
    for (size_t len = 2; len <= n; len <<= 1) {
        const size_t half = len >> 1;
        const size_t tableStep = kMaxFftSize / len;
        for (size_t start = 0; start < n; start += len) {
            for (size_t k = 0; k < half; k++) {
                const float wr = cosTable[k * tableStep];
                const float wi = -sinTable[k * tableStep];
                const size_t a = start + k;
                const size_t b = a + half;
                const float tr = re[b] * wr - im[b] * wi;
                const float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

}  // namespace synapsense
