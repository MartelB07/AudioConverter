#include "decode/Decoder.h"

namespace ac {


std::unique_ptr<Decoder> createDecoder(const StreamInfo& s) {
    if (isPcm(s.codec)) {
        if (s.channels == 0) throw Error("audio track reports zero channels (the file may be damaged)");
        if (s.sampleRate == 0) throw Error("audio track reports a sample rate of 0 (the file may be damaged)");
        return createPcmDecoder(s);
    }
    switch (s.codec) {
        case CodecId::AAC: return createAacDecoder(s);
        case CodecId::MP3:
        case CodecId::MP2:
        case CodecId::MP1: return createMpegAudioDecoder(s);
        case CodecId::FLAC: return createFlacDecoder(s);
        case CodecId::Vorbis: return createVorbisDecoder(s);
        case CodecId::Opus: return createOpusDecoder(s);
        case CodecId::AC3: return createAc3Decoder(s);
        default: break;
    }
    if (s.codec == CodecId::Unknown) {
        std::string tag = s.codecTag.empty() ? "" : " ('" + s.codecTag + "')";
        throw UnsupportedError("the audio codec" + tag + " is not recognised");
    }
    throw UnsupportedError(std::string("the audio codec ") + codecName(s.codec) + " is not supported");
}

uint32_t vorbisOrderToWav(std::vector<float>& samples, int ch) {
    // For each WAV output position, the Vorbis channel it comes from.
    static const int k3[] = {0, 2, 1};
    static const int k5[] = {0, 2, 1, 3, 4};
    static const int k6[] = {0, 2, 1, 5, 3, 4};
    static const int k7[] = {0, 2, 1, 6, 5, 3, 4};
    static const int k8[] = {0, 2, 1, 7, 5, 6, 3, 4};
    const int* map = nullptr;
    switch (ch) {
        case 3: map = k3; break;
        case 5: map = k5; break;
        case 6: map = k6; break;
        case 7: map = k7; break;
        case 8: map = k8; break;
        default: return defaultChannelMask(ch);  // 1, 2, 4 already match WAV order
    }
    float tmp[8];
    for (size_t f = 0; f + size_t(ch) <= samples.size(); f += size_t(ch)) {
        for (int c = 0; c < ch; ++c) tmp[c] = samples[f + size_t(map[c])];
        for (int c = 0; c < ch; ++c) samples[f + size_t(c)] = tmp[c];
    }
    return defaultChannelMask(ch);
}

}  // namespace ac
