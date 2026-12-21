// Vorbis decoder using the vendored stb_vorbis (public domain / MIT).
//
// stb_vorbis's streaming ("pushdata") API consumes Ogg pages, so packets from any
// container (MKV, Ogg, MP4) are wrapped into minimal Ogg pages before decoding.
#include <algorithm>
#include <cstring>

#include "decode/Decoder.h"
#include "decode/XiphLacing.h"

#define STB_VORBIS_HEADER_ONLY
#define STB_VORBIS_NO_STDIO
#include "stb_vorbis.c"

namespace ac {

uint32_t oggCrc(const uint8_t* p, size_t n) {
    static uint32_t table[256];
    static bool init = [] {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t r = i << 24;
            for (int b = 0; b < 8; ++b) r = (r & 0x80000000u) ? (r << 1) ^ 0x04C11DB7u : (r << 1);
            table[i] = r;
        }
        return true;
    }();
    (void)init;
    uint32_t c = 0;
    for (size_t i = 0; i < n; ++i) c = (c << 8) ^ table[((c >> 24) ^ p[i]) & 0xFF];
    return c;
}

namespace {

class OggPageWriter {
public:
    // Appends `packet` as one or more complete Ogg pages.
    void addPacket(std::vector<uint8_t>& out, const uint8_t* data, size_t len, bool bos) {
        std::vector<uint8_t> lacing;
        size_t left = len;
        while (left >= 255) {
            lacing.push_back(255);
            left -= 255;
        }
        lacing.push_back(uint8_t(left));
        size_t seg = 0, dataPos = 0;
        bool continued = false;
        while (seg < lacing.size()) {
            size_t count = std::min<size_t>(255, lacing.size() - seg);
            size_t bytes = 0;
            for (size_t i = 0; i < count; ++i) bytes += lacing[seg + i];
            bool completes = seg + count == lacing.size();
            size_t start = out.size();
            const uint8_t hdr[] = {'O', 'g', 'g', 'S', 0, uint8_t((continued ? 1 : 0) | (bos && seg == 0 ? 2 : 0))};
            out.insert(out.end(), hdr, hdr + 6);
            uint64_t granule = completes ? granule_ : ~uint64_t(0);
            for (int i = 0; i < 8; ++i) out.push_back(uint8_t(granule >> (8 * i)));
            for (int i = 0; i < 4; ++i) out.push_back(uint8_t(kSerial >> (8 * i)));
            for (int i = 0; i < 4; ++i) out.push_back(uint8_t(seq_ >> (8 * i)));
            ++seq_;
            for (int i = 0; i < 4; ++i) out.push_back(0);  // CRC placeholder
            out.push_back(uint8_t(count));
            out.insert(out.end(), lacing.begin() + long(seg), lacing.begin() + long(seg + count));
            out.insert(out.end(), data + dataPos, data + dataPos + bytes);
            uint32_t crc = oggCrc(&out[start], out.size() - start);
            for (int i = 0; i < 4; ++i) out[start + 22 + size_t(i)] = uint8_t(crc >> (8 * i));
            seg += count;
            dataPos += bytes;
            continued = true;
        }
    }

private:
    static constexpr uint32_t kSerial = 0x41435631;
    uint32_t seq_ = 0;
    uint64_t granule_ = 0;
};

class VorbisDecoder : public Decoder {
public:
    explicit VorbisDecoder(const StreamInfo& s) {
        std::vector<std::vector<uint8_t>> headers = splitXiphLacing(s.codecPrivate);
        if (headers.size() != 3 || headers[0].size() < 7 || headers[0][0] != 1)
            throw Error("Vorbis track is missing its setup headers");
        std::vector<uint8_t> pages;
        pager_.addPacket(pages, headers[0].data(), headers[0].size(), true);
        pager_.addPacket(pages, headers[1].data(), headers[1].size(), false);
        pager_.addPacket(pages, headers[2].data(), headers[2].size(), false);
        int used = 0, err = 0;
        v_ = stb_vorbis_open_pushdata(pages.data(), int(pages.size()), &used, &err, nullptr);
        if (!v_) throw Error("could not read the Vorbis setup headers (error " + std::to_string(err) + ")");
        pending_.assign(pages.begin() + used, pages.end());
        stb_vorbis_info info = stb_vorbis_get_info(v_);
        channels_ = info.channels;
        rate_ = info.sample_rate;
    }

    ~VorbisDecoder() override {
        if (v_) stb_vorbis_close(v_);
    }

    void decode(const Packet& pkt, AudioBuffer& out) override {
        out.samples.clear();
        out.sampleRate = rate_;
        out.channels = uint16_t(channels_);
        if (pkt.data.empty()) return;
        pager_.addPacket(pending_, pkt.data.data(), pkt.data.size(), false);
        size_t pos = 0;
        while (pos < pending_.size()) {
            int ch = 0, samples = 0;
            float** pcm = nullptr;
            int used = stb_vorbis_decode_frame_pushdata(v_, pending_.data() + pos, int(pending_.size() - pos), &ch,
                                                        &pcm, &samples);
            if (used == 0) break;
            pos += size_t(used);
            if (samples > 0 && ch == channels_) {
                size_t base = out.samples.size();
                out.samples.resize(base + size_t(samples) * size_t(ch));
                for (int i = 0; i < samples; ++i)
                    for (int c = 0; c < ch; ++c) out.samples[base + size_t(i * ch + c)] = pcm[c][i];
            }
        }
        pending_.erase(pending_.begin(), pending_.begin() + long(pos));
        out.channelMask = vorbisOrderToWav(out.samples, channels_);
    }

private:
    stb_vorbis* v_ = nullptr;
    OggPageWriter pager_;
    std::vector<uint8_t> pending_;
    int channels_ = 0;
    uint32_t rate_ = 0;
};

}  // namespace

std::unique_ptr<Decoder> createVorbisDecoder(const StreamInfo& stream) { return std::make_unique<VorbisDecoder>(stream); }

}  // namespace ac
