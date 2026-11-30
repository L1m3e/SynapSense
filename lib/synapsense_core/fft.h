#pragma once

#include <cstddef>

namespace synapsense {

constexpr size_t kMaxFftSize = 256;

// In-place radix-2 complex FFT. `n` must be a power of two, 2 <= n <= kMaxFftSize.
// Not reentrant: call it from one thread only (it shares a twiddle table).
void fftRadix2(float *re, float *im, size_t n);

}  // namespace synapsense
