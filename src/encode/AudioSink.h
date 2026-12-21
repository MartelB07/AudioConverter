// Output files: receive decoded audio (already at the final rate/channel count) and write it.
#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>

#include "core/Types.h"
#include "encode/WavWriter.h"

namespace ac {

class AudioSink {
public:
    virtual ~AudioSink() = default;
    virtual void write(const AudioBuffer& buf) = 0;
    virtual void finish() = 0;
    virtual uint64_t framesWritten() const = 0;
    virtual int bitrateKbps() const { return 0; }  // 0 for uncompressed output
};

std::unique_ptr<AudioSink> createWavSink(const std::filesystem::path& path, uint32_t rate, uint16_t channels,
                                         WavSampleFormat fmt, uint32_t channelMask);
// rate must be 32000, 44100 or 48000; channels 1 or 2.
std::unique_ptr<AudioSink> createMp3Sink(const std::filesystem::path& path, uint32_t rate, uint16_t channels, int kbps);
// rate must be a standard AAC rate up to 48000; channels 1 or 2.
std::unique_ptr<AudioSink> createM4aSink(const std::filesystem::path& path, uint32_t rate, uint16_t channels, int kbps);

}  // namespace ac
