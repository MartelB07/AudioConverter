// Audio decoding: turns packets of one stream into float PCM.
//
// Packets are either whole codec frames (MP4, MKV, FLV, Ogg) or arbitrary slices of an
// elementary byte stream (MPEG-TS, raw .aac/.mp3/.flac files). Decoders for codecs that
// can arrive as byte streams (AAC/ADTS, MPEG audio, FLAC) buffer input and find frame
// boundaries themselves, so both cases work.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "core/Types.h"

namespace ac {

class Decoder {
public:
    virtual ~Decoder() = default;

    // Decodes one packet. `out` is overwritten; it may contain zero frames
    // (e.g. when a decoder needs more data first).
    virtual void decode(const Packet& pkt, AudioBuffer& out) = 0;

    // Emits any audio still buffered at end of stream.
    virtual void flush(AudioBuffer& out) { out.samples.clear(); }

    // Non-fatal problems worth telling the user about (each reported once).
    std::vector<std::string> warnings;

protected:
    void warnOnce(const std::string& w) {
        for (const auto& x : warnings)
            if (x == w) return;
        warnings.push_back(w);
    }
};

// Creates a decoder for the stream, or throws UnsupportedError naming the codec.
std::unique_ptr<Decoder> createDecoder(const StreamInfo& stream);

// Used by createDecoder.
std::unique_ptr<Decoder> createPcmDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createAacDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createMpegAudioDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createFlacDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createVorbisDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createOpusDecoder(const StreamInfo& stream);
std::unique_ptr<Decoder> createAc3Decoder(const StreamInfo& stream);

// G.711 helpers, exposed for testing.
int16_t alawToLinear(uint8_t a);
int16_t mulawToLinear(uint8_t u);

// Reorders interleaved samples from Vorbis/Opus channel order to WAV order and
// returns the matching WAV speaker mask (0 if the count has no defined layout).
uint32_t vorbisOrderToWav(std::vector<float>& samples, int channels);

}  // namespace ac
