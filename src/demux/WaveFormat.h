// Parses a Windows WAVEFORMATEX / WAVEFORMATEXTENSIBLE structure (used by WAV and AVI).
#pragma once

#include <cstddef>
#include <cstdint>

#include "core/Types.h"

namespace ac {

// Fills codec, sampleRate, channels, bitsPerSample, blockAlign, channelMask,
// bitrate, codecTag and codecPrivate of `s`. Throws Error if the data is too short.
void parseWaveFormatEx(const uint8_t* p, size_t size, StreamInfo& s);

}  // namespace ac
