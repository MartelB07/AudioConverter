// Opus decoder using the vendored libopus 1.4 (BSD licence).
//
// The header comes from Matroska/Ogg ("OpusHead", little-endian) or MP4 ('dOps' box,
// big-endian). Output is always 48 kHz. The encoder's pre-skip is removed here unless
// the container already signals trimming (MP4 edit list).
#include <algorithm>
#include <cmath>
#include <cstring>

#include "decode/Decoder.h"

#include <opus_multistream.h>

namespace ac {

namespace {

struct OpusHeader {
    int channels = 0, preSkip = 0, gain = 0, family = 0, streams = 1, coupled = 0;
    unsigned char mapping[255] = {};
};

OpusHeader parseOpusHeader(const std::vector<uint8_t>& d) {
    OpusHeader h;
    size_t pos;
    bool le;
    if (d.size() >= 19 && std::memcmp(d.data(), "OpusHead", 8) == 0) {
        pos = 9;  // magic + version
        le = true;
    } else if (d.size() >= 11 && d[0] == 0) {  // dOps: version 0
        pos = 1;
        le = false;
    } else {
        throw Error("Opus track is missing its header");
    }
    auto u16 = [&](size_t at) { return le ? rd16le(&d[at]) : rd16be(&d[at]); };
    h.channels = d[pos];
    h.preSkip = u16(pos + 1);
    h.gain = int16_t(u16(pos + 7));
    h.family = d[pos + 9];
    if (h.channels < 1) throw Error("Opus header reports zero channels");
    if (h.family == 0) {
        if (h.channels > 2) throw Error("invalid Opus header (more than 2 channels in family 0)");
        h.streams = 1;
        h.coupled = h.channels == 2 ? 1 : 0;
        h.mapping[0] = 0;
        h.mapping[1] = 1;
    } else {
        size_t m = pos + 10;
        if (d.size() < m + 2 + size_t(h.channels)) throw Error("Opus header is cut short");
        h.streams = d[m];
        h.coupled = d[m + 1];
        std::memcpy(h.mapping, &d[m + 2], size_t(h.channels));
    }
    return h;
}

class OpusDecoder : public Decoder {
public:
    explicit OpusDecoder(const StreamInfo& s) {
        h_ = parseOpusHeader(s.codecPrivate);
        int err = 0;
        dec_ = opus_multistream_decoder_create(48000, h_.channels, h_.streams, h_.coupled, h_.mapping, &err);
        if (!dec_ || err != OPUS_OK) throw Error(std::string("could not set up the Opus decoder: ") + opus_strerror(err));
        skip_ = s.startTrim >= 0 ? 0 : h_.preSkip;
        gain_ = h_.gain ? float(std::pow(10.0, h_.gain / (20.0 * 256.0))) : 1.0f;
        pcm_.resize(5760 * size_t(h_.channels));
    }

    ~OpusDecoder() override {
        if (dec_) opus_multistream_decoder_destroy(dec_);
    }

    void decode(const Packet& pkt, AudioBuffer& out) override {
        out.samples.clear();
        out.sampleRate = 48000;
        out.channels = uint16_t(h_.channels);
        out.channelMask = 0;
        if (pkt.data.empty()) return;
        int n = opus_multistream_decode_float(dec_, pkt.data.data(), opus_int32(pkt.data.size()), pcm_.data(), 5760, 0);
        if (n < 0) {
            warnOnce("some damaged Opus packets were skipped");
            return;
        }
        int start = std::min(n, skip_);
        skip_ -= start;
        out.samples.assign(pcm_.begin() + long(start) * h_.channels, pcm_.begin() + long(n) * h_.channels);
        if (gain_ != 1.0f)
            for (float& v : out.samples) v *= gain_;
        if (h_.family <= 1) out.channelMask = vorbisOrderToWav(out.samples, h_.channels);
    }

private:
    OpusHeader h_;
    OpusMSDecoder* dec_ = nullptr;
    std::vector<float> pcm_;
    int skip_ = 0;
    float gain_ = 1.0f;
};

}  // namespace

std::unique_ptr<Decoder> createOpusDecoder(const StreamInfo& stream) { return std::make_unique<OpusDecoder>(stream); }

}  // namespace ac
