// Raw audio files with no container: ADTS AAC (.aac), MPEG audio (.mp3/.mp2), native FLAC (.flac).
// The file is handed to the decoder in chunks; the decoders find frame boundaries themselves.
#include <algorithm>
#include <cstring>

#include "demux/Demuxer.h"

namespace ac {

namespace {

constexpr size_t kChunk = 64 * 1024;

class ElementaryDemuxer : public Demuxer {
public:
    ElementaryDemuxer(std::unique_ptr<FileReader> r, uint64_t dataStart, StreamInfo s, const char* name)
        : r_(std::move(r)), start_(dataStart), pos_(dataStart), name_(name) {
        streams_.push_back(std::move(s));
        duration_ = streams_[0].duration;
        selected_ = 0;
    }

    const char* formatName() const override { return name_; }

    bool readPacket(Packet& pkt) override {
        if (pos_ >= r_->size()) return false;
        size_t n = size_t(std::min<uint64_t>(kChunk, r_->size() - pos_));
        r_->seek(pos_);
        pkt.data.resize(n);
        pkt.data.resize(r_->readSome(pkt.data.data(), n));
        pos_ += n;
        return !pkt.data.empty();
    }

    double progress() const override {
        uint64_t total = r_->size() - start_;
        return total ? std::min(1.0, double(pos_ - start_) / double(total)) : 1.0;
    }

private:
    std::unique_ptr<FileReader> r_;
    uint64_t start_, pos_;
    const char* name_;
};

uint64_t skipId3(FileReader& r) {
    uint8_t h[10];
    r.seek(0);
    uint64_t pos = 0;
    while (r.readSome(h, 10) == 10 && std::memcmp(h, "ID3", 3) == 0) {
        uint64_t size = (uint64_t(h[6] & 0x7F) << 21) | (uint64_t(h[7] & 0x7F) << 14) | (uint64_t(h[8] & 0x7F) << 7) |
                        uint64_t(h[9] & 0x7F);
        pos += 10 + size + ((h[5] & 0x10) ? 10 : 0);
        r.seek(pos);
    }
    return pos;
}

}  // namespace

std::unique_ptr<Demuxer> createElementaryDemuxer(std::unique_ptr<FileReader> r) {
    uint64_t start = skipId3(*r);
    uint8_t h[64] = {};
    r->seek(start);
    size_t n = r->readSome(h, sizeof h);
    StreamInfo s;
    s.type = StreamType::Audio;

    if (n >= 4 && std::memcmp(h, "fLaC", 4) == 0) {
        // Metadata blocks follow; STREAMINFO is first. Keep them all as codecPrivate.
        uint64_t p = start + 4;
        bool last = false;
        while (!last && p + 4 <= r->size()) {
            r->seek(p);
            uint8_t bh[4];
            r->read(bh, 4);
            last = bh[0] & 0x80;
            p += 4 + rd24be(bh + 1);
        }
        uint64_t metaLen = p - start;
        if (metaLen > (16u << 20)) metaLen = 4 + 4 + 34;
        r->seek(start);
        s.codecPrivate = r->bytes(size_t(std::min<uint64_t>(metaLen, r->size() - start)));
        s.codec = CodecId::FLAC;
        s.codecTag = "flac";
        if (s.codecPrivate.size() >= 4 + 4 + 18) {
            const uint8_t* si = &s.codecPrivate[8];
            s.sampleRate = (uint32_t(si[10]) << 12) | (uint32_t(si[11]) << 4) | (si[12] >> 4);
            s.channels = uint16_t(((si[12] >> 1) & 7) + 1);
            s.bitsPerSample = uint16_t((((si[12] & 1) << 4) | (si[13] >> 4)) + 1);
            uint64_t total = (uint64_t(si[13] & 15) << 32) | rd32be(si + 14);
            if (s.sampleRate) s.duration = double(total) / s.sampleRate;
        }
        return std::make_unique<ElementaryDemuxer>(std::move(r), p, s, "FLAC");
    }

    if (n >= 8 && h[0] == 0x0B && h[1] == 0x77) {  // AC-3 / E-AC-3
        int bsid = h[5] >> 3;
        s.codec = bsid > 10 ? CodecId::EAC3 : CodecId::AC3;
        s.codecTag = bsid > 10 ? "E-AC-3" : "AC-3";
        if (bsid <= 10 && (h[4] >> 6) < 3) {
            static const uint32_t rates[3] = {48000, 44100, 32000};
            static const int chans[8] = {2, 1, 2, 3, 3, 4, 4, 5};
            s.sampleRate = rates[h[4] >> 6];
            int acmod = h[6] >> 5;
            // lfeon follows acmod and its optional 2-bit fields
            int bitpos = 3 + ((acmod & 1) && acmod != 1 ? 2 : 0) + ((acmod & 4) ? 2 : 0) + (acmod == 2 ? 2 : 0);
            uint32_t bits = (uint32_t(h[6]) << 8) | h[7];
            int lfe = (bits >> (15 - bitpos)) & 1;
            s.channels = uint16_t(chans[acmod] + lfe);
            static const int kbps[19] = {32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384, 448, 512, 576, 640};
            if ((h[4] & 0x3F) < 38) {
                s.bitrate = uint32_t(kbps[(h[4] & 0x3F) >> 1]) * 1000;
                s.duration = double(r->size() - start) * 8 / s.bitrate;
            }
        }
        return std::make_unique<ElementaryDemuxer>(std::move(r), start, s, "AC-3");
    }

    if (n >= 7 && h[0] == 0xFF && (h[1] & 0xF6) == 0xF0) {  // ADTS
        static const int rates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350};
        int sf = (h[2] >> 2) & 15;
        if (sf < 13) s.sampleRate = uint32_t(rates[sf]);
        int ch = ((h[2] & 1) << 2) | (h[3] >> 6);
        s.channels = uint16_t(ch == 7 ? 8 : ch);
        s.codec = CodecId::AAC;
        s.codecTag = "ADTS";
        return std::make_unique<ElementaryDemuxer>(std::move(r), start, s, "AAC (ADTS)");
    }

    if (n >= 4 && h[0] == 0xFF && (h[1] & 0xE0) == 0xE0) {  // MPEG audio
        int ver = (h[1] >> 3) & 3, layer = (h[1] >> 1) & 3, brIdx = h[2] >> 4, rateIdx = (h[2] >> 2) & 3;
        if (ver != 1 && layer != 0 && rateIdx != 3) {
            static const int base[3] = {44100, 48000, 32000};
            s.sampleRate = uint32_t(base[rateIdx] >> (ver == 3 ? 0 : ver == 2 ? 1 : 2));
            s.channels = uint16_t((h[3] >> 6) == 3 ? 1 : 2);
            s.codec = layer == 1 ? CodecId::MP3 : layer == 2 ? CodecId::MP2 : CodecId::MP1;
            s.codecTag = "MPEG audio";
            if (layer == 1) {  // duration estimate from the first frame's bitrate (exact for CBR)
                static const int br1[15] = {0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320};
                static const int br2[15] = {0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160};
                if (brIdx > 0 && brIdx < 15) {
                    s.bitrate = uint32_t((ver == 3 ? br1 : br2)[brIdx]) * 1000;
                    s.duration = double(r->size() - start) * 8 / s.bitrate;
                }
            }
            const char* name = layer == 1 ? "MP3" : "MPEG audio";
            return std::make_unique<ElementaryDemuxer>(std::move(r), start, s, name);
        }
    }
    return nullptr;
}

}  // namespace ac
