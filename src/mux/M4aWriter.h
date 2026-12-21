// Writes an audio-only MP4 (.m4a) file with one AAC track.
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

namespace ac {

class M4aWriter {
public:
    // timescale: the AAC core sample rate; frameDuration: samples per frame (1024).
    M4aWriter(const std::filesystem::path& path, uint32_t timescale, int channels, std::vector<uint8_t> asc,
              uint32_t avgBitrate);
    ~M4aWriter();

    void addFrame(const uint8_t* data, size_t size);

    // priming: samples at the start to skip (encoder delay); playSamples: playable length
    // after that (0 = everything after the priming). Written as an edit list for gapless playback.
    void finish(uint64_t priming, uint64_t playSamples);

    uint64_t frames() const { return sizes_.size(); }

private:
    std::ofstream f_;
    uint32_t timescale_;
    int channels_;
    std::vector<uint8_t> asc_;
    uint32_t avgBitrate_;
    uint32_t maxFrame_ = 0;
    uint64_t mdatStart_ = 0, mdatBytes_ = 0;
    std::vector<uint32_t> sizes_;
    bool finished_ = false;
};

}  // namespace ac
