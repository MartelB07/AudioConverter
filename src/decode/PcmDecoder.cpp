// Decoder for every uncompressed PCM variant (integer, float, A-law, mu-law).
// Packets may split sample frames anywhere; leftover bytes are carried to the next packet.
#include <cstring>

#include "decode/Decoder.h"

namespace ac {

int16_t alawToLinear(uint8_t a) {
    a ^= 0x55;
    int t = (a & 0x0F) << 4;
    int seg = (a & 0x70) >> 4;
    switch (seg) {
        case 0: t += 8; break;
        case 1: t += 0x108; break;
        default:
            t += 0x108;
            t <<= seg - 1;
            break;
    }
    return int16_t((a & 0x80) ? t : -t);
}

int16_t mulawToLinear(uint8_t u) {
    u = uint8_t(~u);
    int t = ((u & 0x0F) << 3) + 0x84;
    t <<= (u & 0x70) >> 4;
    return int16_t((u & 0x80) ? (0x84 - t) : (t - 0x84));
}

namespace {

float f32FromBits(uint32_t v) {
    float f;
    std::memcpy(&f, &v, 4);
    return f;
}
double f64FromBits(uint64_t v) {
    double d;
    std::memcpy(&d, &v, 8);
    return d;
}

class PcmDecoder : public Decoder {
public:
    explicit PcmDecoder(const StreamInfo& s)
        : codec_(s.codec), channels_(s.channels), rate_(s.sampleRate), bps_(pcmBytesPerSample(s.codec)) {
        for (int i = 0; i < 256; ++i) {
            alaw_[i] = alawToLinear(uint8_t(i)) / 32768.0f;
            mulaw_[i] = mulawToLinear(uint8_t(i)) / 32768.0f;
        }
    }

    void decode(const Packet& pkt, AudioBuffer& out) override {
        out.sampleRate = rate_;
        out.channels = channels_;
        out.samples.clear();

        const uint8_t* data = pkt.data.data();
        size_t size = pkt.data.size();
        if (!rem_.empty()) {
            rem_.insert(rem_.end(), pkt.data.begin(), pkt.data.end());
            data = rem_.data();
            size = rem_.size();
        }

        size_t frameBytes = size_t(bps_) * channels_;
        size_t frames = size / frameBytes;
        size_t used = frames * frameBytes;
        convert(data, frames * channels_, out.samples);

        std::vector<uint8_t> tail(data + used, data + size);
        rem_.swap(tail);
    }

private:
    void convert(const uint8_t* p, size_t n, std::vector<float>& dst) {
        dst.resize(n);
        float* o = dst.data();
        switch (codec_) {
            case CodecId::PcmU8:
                for (size_t i = 0; i < n; ++i) o[i] = (int(p[i]) - 128) / 128.0f;
                break;
            case CodecId::PcmS8:
                for (size_t i = 0; i < n; ++i) o[i] = int8_t(p[i]) / 128.0f;
                break;
            case CodecId::PcmS16LE:
                for (size_t i = 0; i < n; ++i) o[i] = int16_t(rd16le(p + 2 * i)) / 32768.0f;
                break;
            case CodecId::PcmS16BE:
                for (size_t i = 0; i < n; ++i) o[i] = int16_t(rd16be(p + 2 * i)) / 32768.0f;
                break;
            case CodecId::PcmS24LE:
                for (size_t i = 0; i < n; ++i) o[i] = (int32_t(rd24le(p + 3 * i) << 8) >> 8) / 8388608.0f;
                break;
            case CodecId::PcmS24BE:
                for (size_t i = 0; i < n; ++i) o[i] = (int32_t(rd24be(p + 3 * i) << 8) >> 8) / 8388608.0f;
                break;
            case CodecId::PcmS32LE:
                for (size_t i = 0; i < n; ++i) o[i] = float(int32_t(rd32le(p + 4 * i)) / 2147483648.0);
                break;
            case CodecId::PcmS32BE:
                for (size_t i = 0; i < n; ++i) o[i] = float(int32_t(rd32be(p + 4 * i)) / 2147483648.0);
                break;
            case CodecId::PcmF32LE:
                for (size_t i = 0; i < n; ++i) o[i] = f32FromBits(rd32le(p + 4 * i));
                break;
            case CodecId::PcmF32BE:
                for (size_t i = 0; i < n; ++i) o[i] = f32FromBits(rd32be(p + 4 * i));
                break;
            case CodecId::PcmF64LE:
                for (size_t i = 0; i < n; ++i) o[i] = float(f64FromBits(rd64le(p + 8 * i)));
                break;
            case CodecId::PcmF64BE:
                for (size_t i = 0; i < n; ++i) o[i] = float(f64FromBits(rd64be(p + 8 * i)));
                break;
            case CodecId::PcmALaw:
                for (size_t i = 0; i < n; ++i) o[i] = alaw_[p[i]];
                break;
            case CodecId::PcmMuLaw:
                for (size_t i = 0; i < n; ++i) o[i] = mulaw_[p[i]];
                break;
            default: throw Error("internal error: PCM decoder used for a non-PCM codec");
        }
        // Float sources can contain NaN/inf; replace them so later stages stay sane.
        for (size_t i = 0; i < n; ++i)
            if (!(o[i] == o[i]) || o[i] > 1e6f || o[i] < -1e6f) o[i] = 0.0f;
    }

    CodecId codec_;
    uint16_t channels_;
    uint32_t rate_;
    int bps_;
    std::vector<uint8_t> rem_;
    float alaw_[256];
    float mulaw_[256];
};

}  // namespace

std::unique_ptr<Decoder> createPcmDecoder(const StreamInfo& stream) { return std::make_unique<PcmDecoder>(stream); }

}  // namespace ac
