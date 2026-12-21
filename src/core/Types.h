// Shared types used by every stage of the pipeline:
// demuxer (container) -> packets -> decoder -> AudioBuffer -> encoder.
#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace ac {

// Any failure that should be reported to the user as a plain message.
struct Error : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The input is valid, but uses a container or codec this build cannot handle yet.
struct UnsupportedError : Error {
    using Error::Error;
};

enum class CodecId {
    Unknown,
    // Uncompressed PCM variants
    PcmU8, PcmS8,
    PcmS16LE, PcmS16BE,
    PcmS24LE, PcmS24BE,
    PcmS32LE, PcmS32BE,
    PcmF32LE, PcmF32BE,
    PcmF64LE, PcmF64BE,
    PcmALaw, PcmMuLaw,
    // Compressed audio (recognised so we can name them; decoders arrive in later phases)
    AAC, MP3, MP2, MP1, AC3, EAC3, DTS, TrueHD, FLAC, ALAC, Vorbis, Opus, WMA,
    AMR_NB, AMR_WB, ADPCM_IMA, ADPCM_MS,
};

const char* codecName(CodecId id);
bool isPcm(CodecId id);
int pcmBytesPerSample(CodecId id);  // 0 if not PCM

enum class StreamType { Audio, Video, Subtitle, Other };
const char* streamTypeName(StreamType t);

struct StreamInfo {
    int index = 0;  // position in the container's stream list
    StreamType type = StreamType::Other;
    CodecId codec = CodecId::Unknown;
    std::string codecTag;  // container-specific identifier, e.g. "sowt" or "0x0055"
    uint32_t sampleRate = 0;
    uint16_t channels = 0;
    uint16_t bitsPerSample = 0;
    uint16_t blockAlign = 0;
    uint32_t channelMask = 0;  // WAV-style speaker mask, 0 if unknown
    uint32_t bitrate = 0;      // bits per second, 0 if unknown
    double duration = 0;       // seconds, 0 if unknown
    std::string language;
    std::vector<uint8_t> codecPrivate;  // e.g. AAC AudioSpecificConfig

    // Gapless trimming signalled by the container (e.g. an MP4 edit list):
    // seconds of decoded audio to drop at the start (-1 = container says nothing),
    // and the total playable length after that (0 = unknown / no limit).
    double startTrim = -1;
    double playDuration = 0;
};

// One unit of compressed (or raw PCM) data for the selected stream.
struct Packet {
    std::vector<uint8_t> data;
    double discardEnd = 0;  // seconds of decoded audio to drop from the end of this packet (Matroska DiscardPadding)
};

// Decoded audio. Samples are interleaved floats, nominal range [-1, 1].
// Multichannel audio uses WAV/SMPTE channel order (L R C LFE Ls Rs ...).
struct AudioBuffer {
    uint32_t sampleRate = 0;
    uint16_t channels = 0;
    uint32_t channelMask = 0;  // WAV speaker mask; 0 = standard layout for the channel count
    std::vector<float> samples;

    size_t frames() const { return channels ? samples.size() / channels : 0; }
};

// WAV speaker bits
enum : uint32_t {
    kSpkFL = 0x1, kSpkFR = 0x2, kSpkFC = 0x4, kSpkLFE = 0x8, kSpkBL = 0x10, kSpkBR = 0x20,
    kSpkFLC = 0x40, kSpkFRC = 0x80, kSpkBC = 0x100, kSpkSL = 0x200, kSpkSR = 0x400,
};

// Standard WAV speaker mask for a channel count (0 if there is no standard layout).
uint32_t defaultChannelMask(int channels);

// Endian helpers for reading from memory.
inline uint16_t rd16le(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }
inline uint16_t rd16be(const uint8_t* p) { return uint16_t((p[0] << 8) | p[1]); }
inline uint32_t rd24le(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16); }
inline uint32_t rd24be(const uint8_t* p) { return (uint32_t(p[0]) << 16) | (uint32_t(p[1]) << 8) | uint32_t(p[2]); }
inline uint32_t rd32le(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }
inline uint32_t rd32be(const uint8_t* p) { return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]); }
inline uint64_t rd64le(const uint8_t* p) { return uint64_t(rd32le(p)) | (uint64_t(rd32le(p + 4)) << 32); }
inline uint64_t rd64be(const uint8_t* p) { return (uint64_t(rd32be(p)) << 32) | uint64_t(rd32be(p + 4)); }

// Four-character code as a big-endian integer, e.g. fourcc("moov").
constexpr uint32_t fourcc(const char (&s)[5]) {
    return (uint32_t(uint8_t(s[0])) << 24) | (uint32_t(uint8_t(s[1])) << 16) |
           (uint32_t(uint8_t(s[2])) << 8) | uint32_t(uint8_t(s[3]));
}
std::string fourccToString(uint32_t v);

}  // namespace ac
