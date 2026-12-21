// Streams audio to a WAV file. Switches to RF64 automatically when the data exceeds 4 GB.
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

#include "core/Types.h"

namespace ac {

enum class WavSampleFormat { Int16, Int24, Float32 };

class WavWriter {
public:
    // channelMask: WAV speaker mask, 0 picks the standard layout for the channel count.
    WavWriter(const std::filesystem::path& path, uint32_t sampleRate, uint16_t channels, WavSampleFormat fmt,
              uint32_t channelMask = 0);
    ~WavWriter();

    void write(const AudioBuffer& buf);
    void finish();  // writes the final sizes; must be called for a valid file

    uint64_t framesWritten() const { return frames_; }

private:
    void writeHeader();

    std::ofstream f_;
    uint32_t rate_;
    uint16_t channels_;
    WavSampleFormat fmt_;
    uint32_t mask_;
    int bytesPerSample_;
    uint64_t dataStart_ = 0;
    uint64_t dataBytes_ = 0;
    uint64_t frames_ = 0;
    bool finished_ = false;
    std::vector<uint8_t> scratch_;
};

}  // namespace ac
