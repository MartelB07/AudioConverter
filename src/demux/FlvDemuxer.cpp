// Flash Video reader (.flv): AAC, MP3, PCM and G.711 audio.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "demux/Demuxer.h"

namespace ac {

namespace {

constexpr int kAudioTag = 8, kVideoTag = 9, kScriptTag = 18;

class FlvDemuxer : public Demuxer {
public:
    explicit FlvDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parse(); }

    const char* formatName() const override { return "Flash Video (FLV)"; }

    void selectStream(int index) override {
        if (streams_.at(size_t(index)).type != StreamType::Audio) throw Error("not an audio stream");
        selected_ = index;
        pos_ = dataStart_;
    }

    bool readPacket(Packet& pkt) override {
        for (;;) {
            if (pos_ + 11 > r_->size()) return false;
            r_->seek(pos_);
            uint8_t h[11];
            r_->read(h, 11);
            int type = h[0] & 0x1F;
            uint32_t size = rd24be(h + 1);
            uint64_t body = pos_ + 11;
            pos_ = body + size + 4;
            if (body + size > r_->size()) {
                truncated_ = true;
                pos_ = r_->size();
                return false;
            }
            if (type != kAudioTag || size < 1) continue;
            if (h[0] & 0x20) throw UnsupportedError("this FLV file is encrypted and cannot be converted");
            uint8_t flags = r_->u8();
            int format = flags >> 4;
            size_t skip = 1;
            if (format == 10) {  // AAC: next byte is the packet type (0 = config, 1 = audio)
                if (size < 2 || r_->u8() != 1) continue;
                skip = 2;
            }
            if (size <= skip) continue;
            pkt.data = r_->bytes(size - skip);
            return true;
        }
    }

    double progress() const override { return r_->size() ? std::min(1.0, double(pos_) / double(r_->size())) : 1.0; }

private:
    void parse() {
        uint8_t h[9];
        r_->read(h, 9);
        if (std::memcmp(h, "FLV", 3) != 0) throw Error("not a valid FLV file");
        bool hasAudio = h[4] & 4, hasVideo = h[4] & 1;
        dataStart_ = rd32be(h + 5) + 4;  // skip PreviousTagSize0

        StreamInfo video, audio;
        video.type = StreamType::Video;
        audio.type = StreamType::Audio;
        bool sawAudio = false, sawVideo = false, audioConfigured = false;

        // Scan the first tags for codec details and metadata.
        uint64_t pos = dataStart_;
        for (int n = 0; n < 2000 && pos + 11 <= r_->size(); ++n) {
            r_->seek(pos);
            uint8_t t[11];
            r_->read(t, 11);
            int type = t[0] & 0x1F;
            uint32_t size = rd24be(t + 1);
            uint64_t body = pos + 11;
            if (body + size > r_->size()) break;
            if (type == kScriptTag && size > 0 && size < (4u << 20)) {
                auto d = r_->bytes(size);
                parseMetadata(d);
            } else if (type == kVideoTag && size > 0 && !sawVideo) {
                sawVideo = true;
                int codec = r_->u8() & 15;
                static const char* names[16] = {"?", "JPEG", "H.263", "Screen", "VP6", "VP6A", "Screen2", "H.264",
                                                "?", "?", "?", "?", "HEVC", "?", "?", "?"};
                video.codecTag = names[codec];
            } else if (type == kAudioTag && size > 0) {
                uint8_t f = r_->u8();
                if (!sawAudio) {
                    sawAudio = true;
                    describeAudio(f, audio);
                }
                if ((f >> 4) == 10 && size > 2 && r_->u8() == 0 && !audioConfigured) {
                    audio.codecPrivate = r_->bytes(size - 2);
                    applyAsc(audio);
                    audioConfigured = true;
                }
            }
            if (sawAudio && (audioConfigured || (audio.codec != CodecId::AAC)) && (sawVideo || !hasVideo)) break;
            pos = body + size + 4;
        }

        if (sawVideo || hasVideo) {
            video.index = int(streams_.size());
            video.duration = duration_;
            streams_.push_back(video);
        }
        if (sawAudio || hasAudio) {
            audio.index = int(streams_.size());
            audio.duration = duration_;
            if (!sawAudio) audio.codecTag = "no audio data";
            streams_.push_back(audio);
        }
        pos_ = dataStart_;
    }

    void describeAudio(uint8_t f, StreamInfo& s) {
        int format = f >> 4, rateIdx = (f >> 2) & 3;
        bool is16 = f & 2, stereo = f & 1;
        static const uint32_t rates[4] = {5512, 11025, 22050, 44100};
        s.sampleRate = rates[rateIdx];
        s.channels = stereo ? 2 : 1;
        char tag[24];
        std::snprintf(tag, sizeof tag, "FLV format %d", format);
        s.codecTag = tag;
        switch (format) {
            case 0:  // PCM, platform endian (in practice little-endian)
            case 3: s.codec = is16 ? CodecId::PcmS16LE : CodecId::PcmU8; break;
            case 2:
            case 14: s.codec = CodecId::MP3; if (format == 14) s.sampleRate = 8000; break;
            case 7: s.codec = CodecId::PcmALaw; s.sampleRate = 8000; break;
            case 8: s.codec = CodecId::PcmMuLaw; s.sampleRate = 8000; break;
            case 10: s.codec = CodecId::AAC; break;
            case 1: s.codecTag = "Flash ADPCM"; break;
            case 4: case 5: case 6: s.codecTag = "Nellymoser"; break;
            case 11: s.codecTag = "Speex"; break;
            case 9: s.codecTag = "enhanced FLV audio"; break;
            default: break;
        }
        if (isPcm(s.codec)) s.blockAlign = uint16_t(pcmBytesPerSample(s.codec) * s.channels);
    }

    static void applyAsc(StreamInfo& s) {
        if (s.codecPrivate.size() < 2) return;
        static const int rates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350};
        int idx = ((s.codecPrivate[0] & 7) << 1) | (s.codecPrivate[1] >> 7);
        int ch = (s.codecPrivate[1] >> 3) & 15;
        if (idx < 13) s.sampleRate = uint32_t(rates[idx]);
        if (ch > 0 && ch < 7) s.channels = uint16_t(ch);
    }

    // Minimal AMF0 reader: finds onMetaData.duration.
    void parseMetadata(const std::vector<uint8_t>& d) {
        size_t p = 0;
        auto skipValue = [&](auto& self, int depth) -> bool {
            if (p >= d.size() || depth > 16) return false;
            uint8_t t = d[p++];
            switch (t) {
                case 0: p += 8; return p <= d.size();
                case 1: p += 1; return p <= d.size();
                case 2: {
                    if (p + 2 > d.size()) return false;
                    p += 2 + rd16be(&d[p]);
                    return p <= d.size();
                }
                case 3:
                case 8: {
                    if (t == 8) p += 4;
                    while (p + 3 <= d.size()) {
                        size_t klen = rd16be(&d[p]);
                        if (klen == 0 && d[p + 2] == 9) {
                            p += 3;
                            return true;
                        }
                        std::string key(reinterpret_cast<const char*>(&d[p + 2]),
                                        std::min(klen, d.size() - std::min(d.size(), p + 2)));
                        p += 2 + klen;
                        if (key == "duration" && depth == 0 &&p + 9 <= d.size() && d[p] == 0) {
                            uint64_t b = rd64be(&d[p + 1]);
                            double v;
                            std::memcpy(&v, &b, 8);
                            if (v > 0 && std::isfinite(v)) duration_ = v;
                        }
                        if (!self(self, depth + 1)) return false;
                    }
                    return false;
                }
                case 5:
                case 6: return true;
                case 10: {
                    if (p + 4 > d.size()) return false;
                    uint32_t n = rd32be(&d[p]);
                    p += 4;
                    for (uint32_t i = 0; i < n; ++i)
                        if (!self(self, depth + 1)) return false;
                    return true;
                }
                case 11: p += 10; return p <= d.size();
                default: return false;
            }
        };
        if (!skipValue(skipValue, 0)) return;  // "onMetaData" string
        skipValue(skipValue, 0);               // the metadata object / ECMA array
    }

    std::unique_ptr<FileReader> r_;
    uint64_t dataStart_ = 0, pos_ = 0;
};

}  // namespace

std::unique_ptr<Demuxer> createFlvDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<FlvDemuxer>(std::move(reader));
}

}  // namespace ac
