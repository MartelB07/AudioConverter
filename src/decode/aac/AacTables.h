// AAC tables shared by the decoder and encoder: sample rates and scalefactor band offsets.
#pragma once

#include <cstdint>

namespace ac::aac {

extern const int kSampleRates[13];  // by sampling_frequency_index

struct BandTables {
    const uint16_t* longOff;
    int numLong;
    const uint16_t* shortOff;
    int numShort;
    int tnsMaxLong, tnsMaxShort;
};

BandTables bandTables(int sfIndex);
int samplingIndexForRate(uint32_t rate);  // nearest index (ISO table 4.82)
inline int exactSamplingIndex(uint32_t rate) {
    for (int i = 0; i < 13; ++i)
        if (uint32_t(kSampleRates[i]) == rate) return i;
    return -1;
}

}  // namespace ac::aac