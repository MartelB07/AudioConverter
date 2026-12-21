// MPEG-1 Layer III (MP3) encoder: CBR, 32/44.1/48 kHz, mono or stereo (with M/S joint stereo).
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

namespace ac {

class Mp3Encoder {
public:
    static bool supportsRate(uint32_t rate) { return rate == 32000 || rate == 44100 || rate == 48000; }
    static int nearestBitrate(int kbps);  // snaps to a valid MPEG-1 Layer III bitrate

    Mp3Encoder(uint32_t rate, int channels, int bitrateKbps);
    ~Mp3Encoder();

    // Encodes interleaved float samples (nominal range [-1, 1]); appends finished frames to `out`.
    void encode(const float* samples, size_t frames, std::vector<uint8_t>& out);
    // Encodes the remaining input (zero-padded) and appends the last frames.
    void finish(std::vector<uint8_t>& out);

    // A Xing/"Info" + gapless-info frame describing the finished stream. Write it as the
    // first frame (MP3 players use it for the exact length and encoder delay/padding).
    std::vector<uint8_t> infoFrame(uint64_t totalBytes) const;
    size_t infoFrameSize() const;

    uint64_t audioFrames() const;
    static constexpr int kEncoderDelay = 528;  // measured: samples before the input starts (decoders add 529)

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ac
