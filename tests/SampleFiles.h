// Builds small synthetic container files for tests, so no external tools are needed.
// Each builder returns the file bytes and fills `expected` with the audio it contains
// (interleaved floats, decoded the way the converter should decode them).
#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

namespace samples {

using Bytes = std::vector<uint8_t>;

struct Expected {
    uint32_t sampleRate = 0;
    uint16_t channels = 0;
    std::vector<float> samples;
};

Bytes wav16(uint32_t rate, uint16_t channels, uint32_t frames, Expected& e);
Bytes wav24Extensible6ch(uint32_t rate, uint32_t frames, Expected& e);
Bytes aviU8WithVideo(Expected& e);         // odd chunk sizes, 'rec ' list, AVIX segment
Bytes movSowt16WithVideo(Expected& e);     // QuickTime v0, moov at end, two stsc runs
Bytes movIn24LittleEndian(Expected& e);    // v1 sound description, wave/enda
Bytes movLpcmFloat32BE(Expected& e);       // v2 sound description, 'lpcm'
Bytes mp4Ulaw(Expected& e);                // ISO MP4 with ftyp, moov first, co64
Bytes mp4AacGarbage();                     // 'mp4a' track whose frames are not valid AAC
Bytes mp4Dts();                            // 'dtsc' track (DTS is not supported)
Bytes mp4WithoutMoov();                    // interrupted recording
Bytes mkvPcmLaced(Expected& e);            // unknown-size clusters, Xiph/EBML/fixed lacing, header stripping

void writeFile(const std::filesystem::path& p, const Bytes& b);

}  // namespace samples
