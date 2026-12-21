// AAC-LC encoder producing raw AAC frames (for the M4A writer).
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

namespace ac {

class AacEncoder {
public:
    // Sample rates the encoder accepts (the standard AAC rates up to 48 kHz).
    static bool supportsRate(uint32_t rate);
    static constexpr int kPriming = 1024;  // decoded output starts this many samples late

    AacEncoder(uint32_t rate, int channels, int bitrateKbps);
    ~AacEncoder();

    std::vector<uint8_t> audioSpecificConfig() const;
    int bitrateKbps() const;

    // Encodes interleaved float samples (nominal range [-1, 1]); appends finished frames.
    void encode(const float* samples, size_t frames, std::vector<std::vector<uint8_t>>& out);
    // Encodes the rest (zero padded) so every input sample is decodable.
    void finish(std::vector<std::vector<uint8_t>>& out);

    uint64_t inputFrames() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ac
