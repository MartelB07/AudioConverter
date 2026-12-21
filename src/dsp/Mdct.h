// FFT, DCT-IV and the fast forward/inverse MDCT built on them (used by the AAC codec).
#pragma once

#include <complex>
#include <vector>

namespace ac {

// In-place iterative radix-2 complex FFT. n must be a power of two.
class Fft {
public:
    explicit Fft(int n);
    int size() const { return n_; }
    // inverse=false: X[k] = sum x[j] e^{-2 pi i jk/n};  inverse=true: e^{+...}. No scaling.
    void transform(std::complex<float>* data, bool inverse) const;

private:
    int n_;
    std::vector<int> rev_;
    std::vector<std::complex<float>> tw_;  // e^{-2 pi i k/n}, k < n/2
};

// DCT-IV of even size m (m/2 must be a power of two), unnormalised:
//   out[k] = sum_{j=0}^{m-1} in[j] * cos(pi / m * (j + 1/2) * (k + 1/2))
class Dct4 {
public:
    explicit Dct4(int m);
    void compute(const float* in, float* out) const;  // in and out may be the same array

private:
    int m_;
    Fft fft_;
    std::vector<std::complex<float>> twiddle_;       // e^{-i pi (j + 1/8) / m}, j < m/2
    mutable std::vector<std::complex<float>> work_;  // scratch (one Dct4 per thread)
};

// Inverse MDCT producing N outputs from N/2 coefficients:
//   out[n] = sum_{k=0}^{N/2-1} in[k] * cos(2 pi / N * (n + n0) * (k + 1/2)),  n0 = (N/2 + 1) / 2
// (no normalisation factor; callers scale as their codec specifies).
class Imdct {
public:
    explicit Imdct(int n);
    int size() const { return n_; }
    void compute(const float* in, float* out) const;

private:
    int n_;
    Dct4 dct_;
    mutable std::vector<float> work_;  // scratch (one Imdct per thread)
};

// Reference O(N^2) version of the same transform, for tests.
void imdctReference(const float* in, float* out, int n);

// Forward MDCT producing N/2 coefficients from N inputs:
//   out[k] = sum_{n=0}^{N-1} in[n] * cos(2 pi / N * (n + n0) * (k + 1/2)),  n0 = (N/2 + 1) / 2
class Mdct {
public:
    explicit Mdct(int n);
    void compute(const float* in, float* out) const;

private:
    int n_;
    Dct4 dct_;
    mutable std::vector<float> work_;  // scratch (one Mdct per thread)
};

void mdctReference(const float* in, float* out, int n);

}  // namespace ac
