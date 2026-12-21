#include "demux/WaveFormat.h"

#include <cstdio>

namespace ac {

namespace {

CodecId pcmCodec(int containerBits, bool isFloat) {
    if (isFloat) {
        if (containerBits == 32) return CodecId::PcmF32LE;
        if (containerBits == 64) return CodecId::PcmF64LE;
        return CodecId::Unknown;
    }
    switch (containerBits) {
        case 8: return CodecId::PcmU8;
        case 16: return CodecId::PcmS16LE;
        case 24: return CodecId::PcmS24LE;
        case 32: return CodecId::PcmS32LE;
        default: return CodecId::Unknown;
    }
}

}  // namespace

void parseWaveFormatEx(const uint8_t* p, size_t size, StreamInfo& s) {
    if (size < 14) throw Error("audio format header is too short");
    uint16_t tag = rd16le(p);
    s.channels = rd16le(p + 2);
    s.sampleRate = rd32le(p + 4);
    s.bitrate = rd32le(p + 8) * 8;
    s.blockAlign = rd16le(p + 12);
    s.bitsPerSample = size >= 16 ? rd16le(p + 14) : 0;
    uint16_t cbSize = size >= 18 ? rd16le(p + 16) : 0;
    const uint8_t* extra = p + 18;
    size_t extraSize = size >= 18 ? std::min<size_t>(cbSize, size - 18) : 0;

    // WAVE_FORMAT_EXTENSIBLE: the real format tag is the first two bytes of the SubFormat GUID.
    if (tag == 0xFFFE && extraSize >= 22) {
        uint16_t validBits = rd16le(extra);
        s.channelMask = rd32le(extra + 2);
        tag = rd16le(extra + 6);
        if (validBits) s.bitsPerSample = validBits;
    } else if (extraSize > 0) {
        s.codecPrivate.assign(extra, extra + extraSize);
    }

    char buf[16];
    std::snprintf(buf, sizeof buf, "0x%04X", tag);
    s.codecTag = buf;

    // Bytes each sample occupies on disk (e.g. 20-bit audio stored in 3 bytes).
    int containerBits = (s.bitsPerSample + 7) / 8 * 8;
    if (s.channels && s.blockAlign && s.blockAlign % s.channels == 0) containerBits = s.blockAlign / s.channels * 8;

    switch (tag) {
        case 0x0001: s.codec = pcmCodec(containerBits, false); break;
        case 0x0003: s.codec = pcmCodec(containerBits, true); break;
        case 0x0006: s.codec = CodecId::PcmALaw; break;
        case 0x0007: s.codec = CodecId::PcmMuLaw; break;
        case 0x0002: s.codec = CodecId::ADPCM_MS; break;
        case 0x0011: s.codec = CodecId::ADPCM_IMA; break;
        case 0x0050: s.codec = CodecId::MP2; break;
        case 0x0055: s.codec = CodecId::MP3; break;
        case 0x00FF:
        case 0x1610:
        case 0x4143:
        case 0x706D: s.codec = CodecId::AAC; break;
        case 0x0160:
        case 0x0161:
        case 0x0162:
        case 0x0163: s.codec = CodecId::WMA; break;
        case 0x2000: s.codec = CodecId::AC3; break;
        case 0x2001: s.codec = CodecId::DTS; break;
        case 0xF1AC: s.codec = CodecId::FLAC; break;
        case 0x566F:
        case 0x674F:
        case 0x6750:
        case 0x6751: s.codec = CodecId::Vorbis; break;
        case 0x704F: s.codec = CodecId::Opus; break;
        default: s.codec = CodecId::Unknown; break;
    }
}

}  // namespace ac
