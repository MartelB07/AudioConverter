#include "dsp/Resampler.h"

#include <algorithm>
#include <cmath>

namespace ac {

namespace {

constexpr double kPi = 3.14159265358979323846;

double besselI0(double x) {
    double sum = 1, term = 1;
    for (int k = 1; k < 60; ++k) {
        term *= (x / 2) / k;
        sum += term * term;
    }
    return sum;
}

}  // namespace

Resampler::Resampler(uint32_t inRate, uint32_t outRate, int channels)
    : inRate_(inRate), outRate_(outRate), channels_(channels) {
    if (!inRate || !outRate || channels < 1) throw Error("invalid resampler settings");
    // Cut-off just below the lower Nyquist frequency; when downsampling the filter is
    // stretched so it also removes everything the new rate cannot represent.
    const double ratio = double(outRate) / inRate;
    const double fc = 0.97 * std::min(1.0, ratio);  // relative to the input Nyquist
    const int baseHalf = 32;
    half_ = int(std::ceil(baseHalf / std::min(1.0, ratio)));
    phases_ = 1024;
    const double beta = 9.0;  // Kaiser window: about -90 dB stopband
    const int taps = 2 * half_;
    table_.assign(size_t(phases_ + 1) * size_t(taps), 0.0f);
    for (int p = 0; p <= phases_; ++p) {
        double frac = double(p) / phases_;
        for (int k = 0; k < taps; ++k) {
            // tap k covers input sample (i - half_ + 1 + k); distance from the output time
            double x = (k - half_ + 1) - frac;
            double sinc = x == 0 ? 1.0 : std::sin(kPi * fc * x) / (kPi * fc * x);
            double w = x / half_;
            double win = std::fabs(w) >= 1 ? 0 : besselI0(beta * std::sqrt(1 - w * w)) / besselI0(beta);
            table_[size_t(p) * size_t(taps) + size_t(k)] = float(fc * sinc * win);
        }
    }
    // Pretend there is silence before the first sample (no start-up delay).
    hist_.assign(size_t(half_) * size_t(channels_), 0.0f);
    histStart_ = -half_;
}

void Resampler::process(const AudioBuffer& in, AudioBuffer& out) {
    mask_ = in.channelMask;
    hist_.insert(hist_.end(), in.samples.begin(), in.samples.end());
    inTotal_ += int64_t(in.frames());
    run(out, false);
}

void Resampler::flush(AudioBuffer& out) {
    hist_.insert(hist_.end(), size_t(half_ + 1) * size_t(channels_), 0.0f);
    run(out, true);
}

void Resampler::run(AudioBuffer& out, bool atEnd) {
    out.sampleRate = outRate_;
    out.channels = uint16_t(channels_);
    out.channelMask = mask_;
    out.samples.clear();
    const int taps = 2 * half_;
    const int64_t histEnd = histStart_ + int64_t(hist_.size() / size_t(channels_));
    // Total output for the whole stream: ceil(inTotal * out / in).
    const int64_t outLimit = atEnd ? (inTotal_ * outRate_ + inRate_ - 1) / inRate_ : INT64_MAX;
    for (;;) {
        if (outIndex_ >= outLimit) break;
        // Output n sits at input time t = n * in / out.
        const int64_t num = outIndex_ * int64_t(inRate_);
        const int64_t i = num / outRate_;
        const double frac = double(num % outRate_) / outRate_;
        const int64_t first = i - half_ + 1;
        if (first + taps > histEnd) break;  // need more input
        const double pos = frac * phases_;
        const int p = int(pos);
        const float t = float(pos - p);
        const float* h0 = &table_[size_t(p) * size_t(taps)];
        const float* h1 = h0 + taps;
        const float* src = &hist_[size_t(first - histStart_) * size_t(channels_)];
        for (int c = 0; c < channels_; ++c) {
            float acc = 0;
            for (int k = 0; k < taps; ++k) {
                float h = h0[k] + t * (h1[k] - h0[k]);
                acc += h * src[size_t(k) * size_t(channels_) + size_t(c)];
            }
            out.samples.push_back(acc);
        }
        ++outIndex_;
    }
    // Drop input no longer needed.
    const int64_t nextFirst = (outIndex_ * int64_t(inRate_)) / outRate_ - half_ + 1;
    const int64_t drop = std::max<int64_t>(0, nextFirst - histStart_);
    if (drop > 0) {
        hist_.erase(hist_.begin(), hist_.begin() + long(drop * channels_));
        histStart_ += drop;
    }
}

}  // namespace ac
