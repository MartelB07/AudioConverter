// The conversion pipeline: demux -> decode -> remix -> encode.
#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace ac {

enum class OutputFormat { Wav, Mp3, M4a };

const char* formatExtension(OutputFormat f);  // ".wav" etc.
bool parseOutputFormat(const std::string& s, OutputFormat& out);

struct ConvertOptions {
    OutputFormat format = OutputFormat::Wav;
    int bitrateKbps = 0;  // MP3/M4A only; 0 = default (192 kb/s stereo)
    int sampleRate = 0;   // 0 = keep the source rate
    int channels = 0;     // 0 = keep (1 or 2 to force mono/stereo)
    int wavBits = 16;     // 16, 24 or 32 (float)
    int track = 0;        // 1-based index among audio tracks; 0 = first
};

struct ConvertResult {
    uint64_t frames = 0;
    uint32_t sampleRate = 0;
    uint16_t channels = 0;
    double seconds() const { return sampleRate ? double(frames) / sampleRate : 0; }
    bool truncated = false;  // input ended early; output holds what was readable
    std::vector<std::string> warnings;  // non-fatal issues to show the user
    int bitrateKbps = 0;                // MP3/M4A bitrate (0 for WAV or when copied)
    bool copied = false;                // AAC audio was copied into the M4A without re-encoding
};

// Checks options that don't depend on the input. Throws Error with a user-facing message.
void validateOptions(const ConvertOptions& opt);

// Converts `input` to `output`. Writes to a temporary file first, so a failed
// conversion never leaves a broken or half-written output behind.
// `progress` (optional) receives values in 0..1.
ConvertResult convertFile(const std::filesystem::path& input, const std::filesystem::path& output,
                          const ConvertOptions& opt, const std::function<void(double)>& progress = {});

// Human-readable description of the file's streams (for --info).
std::string describeFile(const std::filesystem::path& input);

}  // namespace ac
