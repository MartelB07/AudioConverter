// Matroska / WebM reader (.mkv, .mka, .webm).
//
// Header elements (Info, Tracks) are parsed up front. Blocks are then found by a flat
// scan from the first Cluster: Cluster and BlockGroup are "entered" rather than skipped,
// so live-recorded files with unknown-size clusters work too. Supports Xiph/EBML/fixed
// lacing and header-stripping compression.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>

#include "demux/Demuxer.h"
#include "demux/WaveFormat.h"

namespace ac {

namespace {

enum : uint32_t {
    kEBML = 0x1A45DFA3, kSegment = 0x18538067, kSeekHead = 0x114D9B74, kInfo = 0x1549A966,
    kTimecodeScale = 0x2AD7B1, kDuration = 0x4489, kTracks = 0x1654AE6B, kTrackEntry = 0xAE,
    kTrackNumber = 0xD7, kTrackType = 0x83, kCodecID = 0x86, kCodecPrivate = 0x63A2, kLanguage = 0x22B59C,
    kLanguageIETF = 0x22B59D, kAudio = 0xE1, kSamplingFrequency = 0xB5, kOutputSamplingFrequency = 0x78B5,
    kChannels = 0x9F, kBitDepth = 0x6264, kContentEncodings = 0x6D80, kContentEncoding = 0x6240,
    kContentEncodingType = 0x5033, kContentCompression = 0x5034, kContentCompAlgo = 0x4254,
    kContentCompSettings = 0x4255, kContentEncryption = 0x5035, kCluster = 0x1F43B675, kBlockGroup = 0xA0,
    kBlock = 0xA1, kSimpleBlock = 0xA3, kCues = 0x1C53BB6B, kTags = 0x1254C367, kChapters = 0x1043A770,
    kAttachments = 0x1941A469, kCodecDelay = 0x56AA, kDiscardPadding = 0x75A2,
};

struct Element {
    uint32_t id = 0;
    uint64_t start = 0, data = 0, size = 0;
    bool unknownSize = false;
    uint64_t end() const { return data + size; }
};

struct Track {
    uint64_t number = 0;
    int type = 0;
    std::string codecId;
    std::vector<uint8_t> priv;
    double rate = 8000, outRate = 0;
    int channels = 1, bitDepth = 0;
    std::string language = "eng";
    int compAlgo = -1;  // -1: none
    std::vector<uint8_t> strip;
    bool encrypted = false;
    uint64_t codecDelayNs = 0;
};

// Builds a 2-byte AAC AudioSpecificConfig for old "A_AAC/MPEG4/LC"-style codec IDs.
std::vector<uint8_t> makeAsc(int aot, double rate, int channels) {
    static const int rates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350};
    int idx = 4;
    double best = 1e18;
    for (int i = 0; i < 13; ++i)
        if (std::fabs(rates[i] - rate) < best) best = std::fabs(rates[i] - rate), idx = i;
    uint16_t v = uint16_t((aot << 11) | (idx << 7) | ((channels & 15) << 3));
    return {uint8_t(v >> 8), uint8_t(v)};
}

class MkvDemuxer : public Demuxer {
public:
    explicit MkvDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parse(); }

    const char* formatName() const override { return isWebm_ ? "WebM" : "Matroska"; }

    void selectStream(int index) override {
        const Track& t = tracks_.at(size_t(index));
        if (t.encrypted) throw UnsupportedError("this audio track is encrypted and cannot be converted");
        if (t.compAlgo >= 0 && t.compAlgo != 3)
            throw UnsupportedError("this Matroska audio track uses zlib/bzip2/LZO compression, which is not supported");
        selected_ = index;
        selectedNumber_ = t.number;
        pos_ = firstCluster_;
        pending_.clear();
    }

    bool readPacket(Packet& pkt) override {
        for (;;) {
            if (!pending_.empty()) {
                pkt = std::move(pending_.front());
                pending_.pop_front();
                return true;
            }
            if (pos_ >= segEnd_ || pos_ + 2 > r_->size()) return false;
            Element e;
            if (!readElement(pos_, segEnd_, e)) {
                if (!resync()) return false;
                continue;
            }
            switch (e.id) {
                case kCluster:
                    pos_ = e.data;  // enter
                    continue;
                case kBlockGroup:
                    groupEnd_ = e.unknownSize ? 0 : e.end();
                    pos_ = e.data;  // enter
                    continue;
                case kSimpleBlock:
                case kBlock:
                    if (e.unknownSize) {
                        if (!resync()) return false;
                        continue;
                    }
                    pos_ = e.end();
                    {
                        size_t before = pending_.size();
                        readBlock(e);
                        if (e.id == kBlock && pending_.size() > before && groupEnd_ > e.end())
                            applyDiscardPadding(e.end(), groupEnd_);
                    }
                    continue;
                default:
                    if (e.unknownSize) {
                        if (!resync()) return false;
                        continue;
                    }
                    pos_ = e.end();
                    continue;
            }
        }
    }

    double progress() const override { return r_->size() ? std::min(1.0, double(pos_) / double(r_->size())) : 1.0; }

private:
    // ---- EBML primitives ----
    bool readVint(uint64_t& value, int& len, bool keepMarker, uint64_t limit) {
        if (r_->tell() >= limit) return false;
        uint8_t first = r_->u8();
        if (first == 0) return false;
        len = 1;
        while (!(first & (0x80 >> (len - 1)))) ++len;
        if (len > 8 || r_->tell() + uint64_t(len - 1) > limit) return false;
        value = keepMarker ? first : (first & (0xFF >> len));
        for (int i = 1; i < len; ++i) value = (value << 8) | r_->u8();
        return true;
    }

    bool readElement(uint64_t at, uint64_t limit, Element& e) {
        if (at + 2 > limit) return false;
        r_->seek(at);
        uint64_t id, size;
        int idLen, sizeLen;
        if (!readVint(id, idLen, true, limit) || idLen > 4) return false;
        if (!readVint(size, sizeLen, false, limit)) return false;
        e.id = uint32_t(id);
        e.start = at;
        e.data = r_->tell();
        e.unknownSize = size == (uint64_t(1) << (7 * sizeLen)) - 1;
        if (e.unknownSize) {
            e.size = limit - e.data;
        } else {
            e.size = size;
            if (e.data + e.size > limit) {
                if (e.data + e.size > r_->size()) truncated_ = true;
                e.size = limit - e.data;
            }
        }
        return true;
    }

    uint64_t readUint(const Element& e) {
        r_->seek(e.data);
        uint64_t v = 0;
        for (uint64_t i = 0; i < e.size && i < 8; ++i) v = (v << 8) | r_->u8();
        return v;
    }
    double readFloat(const Element& e) {
        r_->seek(e.data);
        if (e.size == 4) {
            uint32_t b = r_->u32be();
            float f;
            std::memcpy(&f, &b, 4);
            return f;
        }
        if (e.size == 8) {
            uint64_t b = r_->u64be();
            double d;
            std::memcpy(&d, &b, 8);
            return d;
        }
        return 0;
    }
    std::string readString(const Element& e) {
        r_->seek(e.data);
        auto b = r_->bytes(size_t(std::min<uint64_t>(e.size, 4096)));
        std::string s(b.begin(), b.end());
        s.erase(std::find(s.begin(), s.end(), '\0'), s.end());
        return s;
    }
    std::vector<uint8_t> readBinary(const Element& e) {
        if (e.size > (64u << 20)) throw Error("Matroska header element is unreasonably large");
        r_->seek(e.data);
        return r_->bytes(size_t(e.size));
    }

    template <typename F>
    void forEachChild(const Element& parent, F&& f) {
        uint64_t p = parent.data;
        Element c;
        while (p < parent.end() && readElement(p, parent.end(), c)) {
            f(c);
            if (c.unknownSize) break;
            p = c.end();
        }
    }

    // ---- header parsing ----
    void parse() {
        Element ebml;
        if (!readElement(0, r_->size(), ebml) || ebml.id != kEBML) throw Error("not a valid Matroska file");
        forEachChild(ebml, [&](const Element& c) {
            if (c.id == 0x4282 && readString(c) == "webm") isWebm_ = true;
        });
        Element seg;
        uint64_t p = ebml.end();
        bool found = false;
        while (readElement(p, r_->size(), seg)) {
            if (seg.id == kSegment) {
                found = true;
                break;
            }
            if (seg.unknownSize) break;
            p = seg.end();
        }
        if (!found) throw Error("Matroska file has no Segment (the file may be damaged)");
        segEnd_ = seg.end();

        uint64_t scale = 1000000;
        double durationTicks = 0;
        bool haveTracks = false;
        p = seg.data;
        Element e;
        while (p < segEnd_ && readElement(p, segEnd_, e)) {
            if (e.id == kInfo) {
                forEachChild(e, [&](const Element& c) {
                    if (c.id == kTimecodeScale) scale = readUint(c);
                    else if (c.id == kDuration) durationTicks = readFloat(c);
                });
            } else if (e.id == kTracks) {
                parseTracks(e);
                haveTracks = true;
            } else if (e.id == kCluster) {
                if (!firstCluster_) firstCluster_ = e.start;
                if (haveTracks) break;
            }
            if (e.unknownSize) break;
            p = e.end();
        }
        if (!haveTracks) throw Error("Matroska file has no track list (the file may be damaged)");
        if (!firstCluster_) firstCluster_ = segEnd_;
        duration_ = durationTicks * double(scale) / 1e9;

        for (size_t i = 0; i < tracks_.size(); ++i) {
            StreamInfo s = toStreamInfo(tracks_[i]);
            s.index = int(i);
            s.duration = duration_;
            streams_.push_back(s);
        }
        pos_ = firstCluster_;
    }

    void parseTracks(const Element& tracks) {
        forEachChild(tracks, [&](const Element& te) {
            if (te.id != kTrackEntry) return;
            Track t;
            forEachChild(te, [&](const Element& c) {
                switch (c.id) {
                    case kTrackNumber: t.number = readUint(c); break;
                    case kTrackType: t.type = int(readUint(c)); break;
                    case kCodecID: t.codecId = readString(c); break;
                    case kCodecPrivate: t.priv = readBinary(c); break;
                    case kLanguage: t.language = readString(c); break;
                    case kLanguageIETF: t.language = readString(c); break;
                    case kCodecDelay: t.codecDelayNs = readUint(c); break;
                    case kAudio:
                        forEachChild(c, [&](const Element& a) {
                            if (a.id == kSamplingFrequency) t.rate = readFloat(a);
                            else if (a.id == kOutputSamplingFrequency) t.outRate = readFloat(a);
                            else if (a.id == kChannels) t.channels = int(readUint(a));
                            else if (a.id == kBitDepth) t.bitDepth = int(readUint(a));
                        });
                        break;
                    case kContentEncodings:
                        forEachChild(c, [&](const Element& enc) {
                            if (enc.id != kContentEncoding) return;
                            forEachChild(enc, [&](const Element& x) {
                                if (x.id == kContentEncodingType && readUint(x) == 1) t.encrypted = true;
                                if (x.id == kContentEncryption) t.encrypted = true;
                                if (x.id == kContentCompression) {
                                    t.compAlgo = 0;
                                    forEachChild(x, [&](const Element& y) {
                                        if (y.id == kContentCompAlgo) t.compAlgo = int(readUint(y));
                                        else if (y.id == kContentCompSettings) t.strip = readBinary(y);
                                    });
                                }
                            });
                        });
                        break;
                    default: break;
                }
            });
            tracks_.push_back(std::move(t));
        });
    }

    StreamInfo toStreamInfo(const Track& t) {
        StreamInfo s;
        s.codecTag = t.codecId;
        s.language = (t.language == "und") ? "" : t.language;
        s.type = t.type == 1 ? StreamType::Video : t.type == 2 ? StreamType::Audio : t.type == 17 ? StreamType::Subtitle
                                                                                                    : StreamType::Other;
        if (s.type != StreamType::Audio) return s;
        s.sampleRate = uint32_t(std::lround(t.outRate > 0 ? t.outRate : t.rate));
        s.channels = uint16_t(t.channels);
        s.bitsPerSample = uint16_t(t.bitDepth);
        s.codecPrivate = t.priv;
        const std::string& id = t.codecId;
        auto starts = [&](const char* p) { return id.rfind(p, 0) == 0; };
        if (id == "A_AAC") {
            s.codec = CodecId::AAC;
        } else if (starts("A_AAC/")) {
            s.codec = CodecId::AAC;
            if (s.codecPrivate.empty()) {
                int aot = id.find("/MAIN") != std::string::npos  ? 1
                          : id.find("/SSR") != std::string::npos ? 3
                          : id.find("/LTP") != std::string::npos ? 4
                                                                 : 2;
                double coreRate = t.rate;
                if (id.find("/SBR") != std::string::npos && coreRate > 24000) coreRate /= 2;
                s.codecPrivate = makeAsc(aot, coreRate, t.channels);
            }
        } else if (id == "A_MPEG/L3") {
            s.codec = CodecId::MP3;
        } else if (id == "A_MPEG/L2") {
            s.codec = CodecId::MP2;
        } else if (id == "A_MPEG/L1") {
            s.codec = CodecId::MP1;
        } else if (id == "A_FLAC") {
            s.codec = CodecId::FLAC;
        } else if (id == "A_VORBIS") {
            s.codec = CodecId::Vorbis;
        } else if (id == "A_OPUS") {
            s.codec = CodecId::Opus;
            s.sampleRate = 48000;
        } else if (id == "A_PCM/INT/LIT" || id == "A_PCM/INT/BIG") {
            bool le = id == "A_PCM/INT/LIT";
            switch (t.bitDepth) {
                case 8: s.codec = le ? CodecId::PcmU8 : CodecId::PcmS8; break;
                case 16: s.codec = le ? CodecId::PcmS16LE : CodecId::PcmS16BE; break;
                case 24: s.codec = le ? CodecId::PcmS24LE : CodecId::PcmS24BE; break;
                case 32: s.codec = le ? CodecId::PcmS32LE : CodecId::PcmS32BE; break;
                default: break;
            }
        } else if (id == "A_PCM/FLOAT/IEEE") {
            s.codec = t.bitDepth == 64 ? CodecId::PcmF64LE : CodecId::PcmF32LE;
        } else if (id == "A_AC3") {
            s.codec = CodecId::AC3;
        } else if (id == "A_EAC3") {
            s.codec = CodecId::EAC3;
        } else if (starts("A_DTS")) {
            s.codec = CodecId::DTS;
        } else if (id == "A_TRUEHD") {
            s.codec = CodecId::TrueHD;
        } else if (id == "A_ALAC") {
            s.codec = CodecId::ALAC;
        } else if (id == "A_MS/ACM" && t.priv.size() >= 16) {
            StreamInfo w;
            parseWaveFormatEx(t.priv.data(), t.priv.size(), w);
            s.codec = w.codec;
            s.codecPrivate = w.codecPrivate;
            s.blockAlign = w.blockAlign;
            s.channelMask = w.channelMask;
            if (!s.bitsPerSample) s.bitsPerSample = w.bitsPerSample;
        }
        if (isPcm(s.codec)) s.blockAlign = uint16_t(pcmBytesPerSample(s.codec) * s.channels);
        if (t.codecDelayNs > 0 && t.codecDelayNs < 1000000000ull) s.startTrim = double(t.codecDelayNs) / 1e9;
        return s;
    }

    // ---- blocks ----
    void readBlock(const Element& e) {
        r_->seek(e.data);
        uint64_t track;
        int len;
        if (!readVint(track, len, false, e.end())) return;
        if (track != selectedNumber_) return;
        if (e.size < uint64_t(len) + 3) return;
        r_->skip(2);  // relative timecode
        uint8_t flags = r_->u8();
        size_t remaining = size_t(e.end() - r_->tell());
        std::vector<uint8_t> data(remaining);
        size_t got = r_->readSome(data.data(), remaining);
        if (got < remaining) {
            truncated_ = true;
            data.resize(got);
        }
        splitLaced(data, (flags >> 1) & 3);
    }

    void splitLaced(const std::vector<uint8_t>& d, int lacing) {
        const Track& t = tracks_[size_t(selected_)];
        auto push = [&](size_t from, size_t n) {
            Packet f;
            f.data.reserve(t.strip.size() + n);
            if (t.compAlgo == 3) f.data.insert(f.data.end(), t.strip.begin(), t.strip.end());
            f.data.insert(f.data.end(), d.begin() + long(from), d.begin() + long(from + n));
            pending_.push_back(std::move(f));
        };
        if (lacing == 0) {
            push(0, d.size());
            return;
        }
        if (d.empty()) return;
        size_t count = size_t(d[0]) + 1, p = 1;
        std::vector<size_t> sizes;
        if (lacing == 1) {  // Xiph
            for (size_t i = 0; i + 1 < count; ++i) {
                size_t s = 0;
                for (;;) {
                    if (p >= d.size()) return;
                    uint8_t b = d[p++];
                    s += b;
                    if (b < 255) break;
                }
                sizes.push_back(s);
            }
        } else if (lacing == 3) {  // EBML
            auto vint = [&](uint64_t& v, int& n) {
                if (p >= d.size() || d[p] == 0) return false;
                uint8_t first = d[p];
                n = 1;
                while (!(first & (0x80 >> (n - 1)))) ++n;
                if (p + size_t(n) > d.size()) return false;
                v = first & (0xFF >> n);
                for (int i = 1; i < n; ++i) v = (v << 8) | d[p + size_t(i)];
                p += size_t(n);
                return true;
            };
            uint64_t v;
            int n;
            if (count > 1) {
                if (!vint(v, n)) return;
                int64_t prev = int64_t(v);
                sizes.push_back(size_t(prev));
                for (size_t i = 1; i + 1 < count; ++i) {
                    if (!vint(v, n)) return;
                    int64_t diff = int64_t(v) - ((int64_t(1) << (7 * n - 1)) - 1);
                    prev += diff;
                    if (prev < 0) return;
                    sizes.push_back(size_t(prev));
                }
            }
        } else {  // fixed
            size_t each = (d.size() - 1) / count;
            for (size_t i = 0; i + 1 < count; ++i) sizes.push_back(each);
        }
        size_t used = 0;
        for (size_t s : sizes) used += s;
        if (p + used > d.size()) return;
        for (size_t s : sizes) {
            push(p, s);
            p += s;
        }
        push(p, d.size() - p);
    }

    // DiscardPadding (signed, nanoseconds) follows the Block inside its BlockGroup.
    void applyDiscardPadding(uint64_t from, uint64_t to) {
        uint64_t p = from;
        Element c;
        while (p < to && readElement(p, to, c)) {
            if (c.id == kDiscardPadding && c.size >= 1 && c.size <= 8) {
                uint64_t v = readUint(c);
                int bits = int(c.size) * 8;
                int64_t ns = bits < 64 && (v >> (bits - 1)) ? int64_t(v | (~uint64_t(0) << bits)) : int64_t(v);
                if (ns > 0) pending_.back().discardEnd = double(ns) / 1e9;
            }
            if (c.unknownSize) break;
            p = c.end();
        }
    }

    // Damaged data: look for the next Cluster ID.
    bool resync() {
        static const uint8_t magic[4] = {0x1F, 0x43, 0xB6, 0x75};
        uint64_t p = pos_ + 1;
        std::vector<uint8_t> buf(64 * 1024);
        while (p + 4 <= segEnd_ && p + 4 <= r_->size()) {
            r_->seek(p);
            size_t got = r_->readSome(buf.data(), buf.size());
            if (got < 4) break;
            for (size_t i = 0; i + 4 <= got; ++i)
                if (std::memcmp(&buf[i], magic, 4) == 0) {
                    pos_ = p + i;
                    truncated_ = true;
                    return true;
                }
            p += got - 3;
        }
        pos_ = segEnd_;
        return false;
    }

    std::unique_ptr<FileReader> r_;
    std::vector<Track> tracks_;
    bool isWebm_ = false;
    uint64_t segEnd_ = 0, firstCluster_ = 0, pos_ = 0, selectedNumber_ = 0;
    std::deque<Packet> pending_;
    uint64_t groupEnd_ = 0;
};

}  // namespace

std::unique_ptr<Demuxer> createMkvDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<MkvDemuxer>(std::move(reader));
}

}  // namespace ac
