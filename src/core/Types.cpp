#include "core/Types.h"

namespace ac {

const char* codecName(CodecId id) {
    switch (id) {
        case CodecId::Unknown: return "unknown";
        case CodecId::PcmU8: return "PCM unsigned 8-bit";
        case CodecId::PcmS8: return "PCM signed 8-bit";
        case CodecId::PcmS16LE: return "PCM 16-bit little-endian";
        case CodecId::PcmS16BE: return "PCM 16-bit big-endian";
        case CodecId::PcmS24LE: return "PCM 24-bit little-endian";
        case CodecId::PcmS24BE: return "PCM 24-bit big-endian";
        case CodecId::PcmS32LE: return "PCM 32-bit little-endian";
        case CodecId::PcmS32BE: return "PCM 32-bit big-endian";
        case CodecId::PcmF32LE: return "PCM float 32-bit little-endian";
        case CodecId::PcmF32BE: return "PCM float 32-bit big-endian";
        case CodecId::PcmF64LE: return "PCM float 64-bit little-endian";
        case CodecId::PcmF64BE: return "PCM float 64-bit big-endian";
        case CodecId::PcmALaw: return "PCM A-law";
        case CodecId::PcmMuLaw: return "PCM mu-law";
        case CodecId::AAC: return "AAC";
        case CodecId::MP3: return "MP3";
        case CodecId::MP2: return "MPEG Layer II";
        case CodecId::MP1: return "MPEG Layer I";
        case CodecId::AC3: return "AC-3 (Dolby Digital)";
        case CodecId::EAC3: return "E-AC-3 (Dolby Digital Plus)";
        case CodecId::DTS: return "DTS";
        case CodecId::TrueHD: return "Dolby TrueHD";
        case CodecId::FLAC: return "FLAC";
        case CodecId::ALAC: return "Apple Lossless (ALAC)";
        case CodecId::Vorbis: return "Vorbis";
        case CodecId::Opus: return "Opus";
        case CodecId::WMA: return "Windows Media Audio";
        case CodecId::AMR_NB: return "AMR-NB";
        case CodecId::AMR_WB: return "AMR-WB";
        case CodecId::ADPCM_IMA: return "IMA ADPCM";
        case CodecId::ADPCM_MS: return "Microsoft ADPCM";
    }
    return "unknown";
}

int pcmBytesPerSample(CodecId id) {
    switch (id) {
        case CodecId::PcmU8:
        case CodecId::PcmS8:
        case CodecId::PcmALaw:
        case CodecId::PcmMuLaw: return 1;
        case CodecId::PcmS16LE:
        case CodecId::PcmS16BE: return 2;
        case CodecId::PcmS24LE:
        case CodecId::PcmS24BE: return 3;
        case CodecId::PcmS32LE:
        case CodecId::PcmS32BE:
        case CodecId::PcmF32LE:
        case CodecId::PcmF32BE: return 4;
        case CodecId::PcmF64LE:
        case CodecId::PcmF64BE: return 8;
        default: return 0;
    }
}

bool isPcm(CodecId id) { return pcmBytesPerSample(id) != 0; }

const char* streamTypeName(StreamType t) {
    switch (t) {
        case StreamType::Audio: return "audio";
        case StreamType::Video: return "video";
        case StreamType::Subtitle: return "subtitle";
        case StreamType::Other: return "other";
    }
    return "other";
}

uint32_t defaultChannelMask(int ch) {
    switch (ch) {
        case 1: return kSpkFC;
        case 2: return kSpkFL | kSpkFR;
        case 3: return kSpkFL | kSpkFR | kSpkFC;
        case 4: return kSpkFL | kSpkFR | kSpkBL | kSpkBR;
        case 5: return kSpkFL | kSpkFR | kSpkFC | kSpkBL | kSpkBR;
        case 6: return kSpkFL | kSpkFR | kSpkFC | kSpkLFE | kSpkBL | kSpkBR;
        case 7: return kSpkFL | kSpkFR | kSpkFC | kSpkLFE | kSpkBC | kSpkSL | kSpkSR;
        case 8: return kSpkFL | kSpkFR | kSpkFC | kSpkLFE | kSpkBL | kSpkBR | kSpkSL | kSpkSR;
        default: return 0;
    }
}

std::string fourccToString(uint32_t v) {
    std::string s(4, ' ');
    for (int i = 0; i < 4; ++i) {
        char c = char((v >> (24 - 8 * i)) & 0xFF);
        s[i] = (c >= 32 && c < 127) ? c : '?';
    }
    return s;
}

}  // namespace ac
