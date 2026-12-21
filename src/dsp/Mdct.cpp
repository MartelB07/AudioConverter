#include "dsp/Mdct.h"

#include <cmath>
#include <stdexcept>

namespace ac {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

Fft::Fft(int n) : n_(n), rev_(size_t(n)), tw_(size_t(n / 2)) {
    if (n < 2 || (n & (n - 1))) throw std::invalid_argument("FFT size must be a power of two");
    int bits = 0;
    while ((1 << bits) < n) ++bits;
    for (int i = 0; i < n; ++i) {
        int r = 0;
        for (int b = 0; b < bits; ++b)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev_[size_t(i)] = r;
    }
    for (int k = 0; k < n / 2; ++k)
        tw_[size_t(k)] = std::complex<float>(float(std::cos(2 * kPi * k / n)), float(-std::sin(2 * kPi * k / n)));
}

void Fft::transform(std::complex<float>* d, bool inverse) const {
    for (int i = 0; i < n_; ++i)
        if (i < rev_[size_t(i)]) std::swap(d[i], d[rev_[size_t(i)]]);
    for (int len = 2; len <= n_; len <<= 1) {
        int half = len >> 1;
        int step = n_ / len;
        for (int i = 0; i < n_; i += len) {
            for (int j = 0; j < half; ++j) {
                std::complex<float> w = tw_[size_t(j * step)];
                if (inverse) w = std::conj(w);
                std::complex<float> t = d[i + j + half] * w;
                d[i + j + half] = d[i + j] - t;
                d[i + j] += t;
            }
        }
    }
}

// With h = m/2, pair the inputs as c[j] = in[2j] + i*in[m-1-2j]. Let
//   theta = pi/m * (2j + 1/2) * (2k + 1/2) = 2 pi jk/h + pi/m * (j + 1/8) + pi/m * (k + 1/8).
// The cosines the DCT-IV needs at output indices 2k and m-1-2k reduce to +-cos(theta) and
// sin(theta), which gives
//   out[2k] - i*out[m-1-2k] = sum_j c[j] * e^{-i theta}.
// The three terms of theta are an h-point FFT and one twiddle on each side of it.
Dct4::Dct4(int m) : m_(m), fft_(m / 2), twiddle_(size_t(m / 2)), work_(size_t(m / 2)) {
    for (int j = 0; j < m / 2; ++j) {
        const double angle = kPi * (j + 0.125) / m;
        twiddle_[size_t(j)] = {float(std::cos(angle)), float(-std::sin(angle))};
    }
}

void Dct4::compute(const float* in, float* out) const {
    // Written out because std::complex's operator* also handles NaN/infinity, which is slow.
    auto mul = [](std::complex<float> a, std::complex<float> b) {
        return std::complex<float>(a.real() * b.real() - a.imag() * b.imag(),
                                   a.real() * b.imag() + a.imag() * b.real());
    };
    const int h = m_ / 2;
    for (int j = 0; j < h; ++j) work_[size_t(j)] = mul({in[2 * j], in[m_ - 1 - 2 * j]}, twiddle_[size_t(j)]);
    fft_.transform(work_.data(), false);
    for (int k = 0; k < h; ++k) {
        const std::complex<float> y = mul(work_[size_t(k)], twiddle_[size_t(k)]);
        out[2 * k] = y.real();
        out[m_ - 1 - 2 * k] = -y.imag();
    }
}

// With m = N/2, the MDCT kernel is the DCT-IV kernel shifted by m/2 samples:
//   cos(pi/m * (n + m/2 + 1/2) * (k + 1/2)).
// As a function of position the DCT-IV kernel is odd about m and changes sign every 2m, so
// both transforms are a DCT-IV of size m plus a fold (forward) or an unfold (inverse).
Imdct::Imdct(int n) : n_(n), dct_(n / 2), work_(size_t(n / 2)) {}

void Imdct::compute(const float* in, float* out) const {
    const int m = n_ / 2, h = m / 2;
    dct_.compute(in, work_.data());
    const float* v = work_.data();
    for (int i = 0; i < h; ++i) out[i] = v[h + i];                  // positions h .. m-1
    for (int i = 0; i < m; ++i) out[h + i] = -v[m - 1 - i];         // m .. 2m-1: odd about m
    for (int i = 0; i < h; ++i) out[h + m + i] = -v[i];             // 2m .. : sign change
}

Mdct::Mdct(int n) : n_(n), dct_(n / 2), work_(size_t(n / 2)) {}

void Mdct::compute(const float* in, float* out) const {
    // The transpose of the unfold above: each input lands on the DCT-IV position it aliases to.
    const int m = n_ / 2, h = m / 2;
    float* u = work_.data();
    for (int i = 0; i < h; ++i) {
        u[i] = -in[h + m - 1 - i] - in[h + m + i];
        u[h + i] = in[i] - in[m - 1 - i];
    }
    dct_.compute(u, out);
}

void mdctReference(const float* in, float* out, int n) {
    const double n0 = (n / 2.0 + 1.0) / 2.0;
    for (int k = 0; k < n / 2; ++k) {
        double s = 0;
        for (int i = 0; i < n; ++i) s += in[i] * std::cos(2 * kPi / n * (i + n0) * (k + 0.5));
        out[k] = float(s);
    }
}

void imdctReference(const float* in, float* out, int n) {
    const double n0 = (n / 2.0 + 1.0) / 2.0;
    for (int i = 0; i < n; ++i) {
        double s = 0;
        for (int k = 0; k < n / 2; ++k) s += in[k] * std::cos(2 * kPi / n * (i + n0) * (k + 0.5));
        out[i] = float(s);
    }
}

}  // namespace ac
