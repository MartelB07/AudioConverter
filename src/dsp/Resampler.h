// High-quality sample-rate converter (windowed-sinc, any ratio), streaming.
#pragma once

#include <cstdint>
#include <vector>

#include "core/Types.h"

namespace ac {

class Resampler {
public:
    Resampler(uint32_t inRate, uint32_t outRate, int channels);

    // Converts a block; output length follows the exact rate ratio over the whole stream.
    void process(const AudioBuffer& in, AudioBuffer& out);
    // Emits the remaining output at end of stream (the filter's look-ahead).
    void flush(AudioBuffer& out);

private:
    void run(AudioBuffer& out, bool atEnd);

    uint32_t inRate_, outRate_;
    int channels_;
    int half_;     // filter half-width in input samples
    int phases_;   // table resolution per input sample
    std::vector<float> table_;  // (phases_ + 1) x (2 * half_) taps
    std::vector<float> hist_;   // interleaved input, starting at absolute index histStart_
    int64_t histStart_ = 0;     // absolute input index of hist_[0]
    int64_t inTotal_ = 0;       // input frames received
    int64_t outIndex_ = 0;      // next output frame index
    uint32_t mask_ = 0;
};

}  // namespace ac
