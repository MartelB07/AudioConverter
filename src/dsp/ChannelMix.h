// Channel count conversion (mono <-> stereo, surround -> stereo/mono).
#pragma once

#include "core/Types.h"

namespace ac {

// Converts `in` to `outChannels` (1 or 2, or the same count as the input).
// Input channels are in WAV order; in.channelMask names the speakers (0 = the
// standard layout for the channel count). LFE is dropped, centre/surrounds at -3 dB.
void remixChannels(const AudioBuffer& in, int outChannels, AudioBuffer& out);

}  // namespace ac
