// MP4 / MOV / M4V / 3GP reader (ISO base media file format and QuickTime).
//
// Reads the sample tables in 'moov' (stsd/stsc/stsz/stco) and returns:
//  - for PCM tracks: whole chunks (split into <= 1 MiB pieces), since every
//    "sample" is a single audio frame and reading them one by one would be slow;
//  - for compressed tracks: one packet per sample (e.g. one AAC frame).
// Fragmented MP4 (moof/traf/trun) is supported: sample locations are collected from every
// movie fragment at open. A single-entry edit list is reported as gapless trimming.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>

#include "demux/Demuxer.h"

namespace ac {

namespace {

struct Box {
    uint32_t type = 0;
    uint64_t start = 0, body = 0, end = 0;
};

struct Track {
    StreamInfo info;
    uint32_t handler = 0;
    uint32_t timescale = 0;
    uint64_t mediaDuration = 0;
    std::vector<uint64_t> chunkOffsets;
    struct Stsc {
        uint32_t firstChunk, samplesPerChunk;
    };
    std::vector<Stsc> stsc;
    uint32_t constSampleSize = 0;
    uint32_t sampleCount = 0;
    std::vector<uint32_t> sampleSizes;
    uint32_t pcmFrameBytes = 0;
    bool encrypted = false;
    uint32_t trackId = 0;
    struct FragSample {
        uint64_t offset;
        uint32_t size;
    };
    std::vector<FragSample> frags;  // fragmented MP4 samples, in file order
    uint64_t fragDuration = 0;      // sum of fragment sample durations (media timescale)
    int64_t elstMediaTime = -1;
    uint64_t elstDuration = 0;
    bool elstUsable = false;
};

constexpr size_t kMaxPcmRead = 1 << 20;

class Mp4Demuxer : public Demuxer {
public:
    explicit Mp4Demuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parse(); }

    const char* formatName() const override { return isQuickTime_ ? "QuickTime MOV" : "MP4"; }

    void selectStream(int index) override {
        Track& t = tracks_.at(size_t(index));
        if (t.encrypted) throw UnsupportedError("this audio track is encrypted (DRM-protected) and cannot be converted");
        selected_ = index;
        chunk_ = 0;
        stscIdx_ = 0;
        sampleIdx_ = 0;
        inChunk_ = false;
        fragIdx_ = 0;
    }

    bool readPacket(Packet& pkt) override {
        if (selected_ < 0) return false;
        Track& t = tracks_[size_t(selected_)];
        if (!t.frags.empty()) {
            while (fragIdx_ < t.frags.size()) {
                const Track::FragSample& f = t.frags[fragIdx_++];
                if (f.size == 0) continue;
                return readAt(f.offset, f.size, pkt);
            }
            return false;
        }
        bool pcm = isPcm(t.info.codec);
        for (;;) {
            if (!inChunk_) {
                if (chunk_ >= t.chunkOffsets.size() || sampleIdx_ >= t.sampleCount) return false;
                uint32_t n = std::min(samplesInChunk(t, chunk_), t.sampleCount - sampleIdx_);
                chunkPos_ = t.chunkOffsets[chunk_];
                inChunk_ = true;
                samplesLeft_ = n;
                if (pcm) {
                    uint64_t bytes = 0;
                    if (t.constSampleSize) {
                        uint32_t per = t.constSampleSize < t.pcmFrameBytes || t.constSampleSize == 1 ? t.pcmFrameBytes
                                                                                                      : t.constSampleSize;
                        bytes = uint64_t(n) * per;
                    } else {
                        for (uint32_t i = 0; i < n; ++i) bytes += t.sampleSizes[sampleIdx_ + i];
                    }
                    sampleIdx_ += n;
                    chunkRemain_ = bytes;
                    samplesLeft_ = 0;
                }
            }

            if (pcm) {
                if (chunkRemain_ == 0) {
                    inChunk_ = false;
                    ++chunk_;
                    continue;
                }
                size_t take = size_t(std::min<uint64_t>(chunkRemain_, kMaxPcmRead));
                if (!readAt(chunkPos_, take, pkt)) return false;
                chunkPos_ += take;
                chunkRemain_ -= take;
                return true;
            }

            if (samplesLeft_ == 0) {
                inChunk_ = false;
                ++chunk_;
                continue;
            }
            uint32_t size = t.constSampleSize ? t.constSampleSize : t.sampleSizes[sampleIdx_];
            ++sampleIdx_;
            --samplesLeft_;
            uint64_t at = chunkPos_;
            chunkPos_ += size;
            if (size == 0) continue;
            if (!readAt(at, size, pkt)) return false;
            return true;
        }
    }

    double progress() const override {
        if (selected_ < 0) return 0;
        const Track& t = tracks_[size_t(selected_)];
        if (!t.frags.empty()) return std::min(1.0, double(fragIdx_) / double(t.frags.size()));
        return t.sampleCount ? std::min(1.0, double(sampleIdx_) / t.sampleCount) : 1.0;
    }

private:
    // ---- packet reading helpers ----
    bool readAt(uint64_t pos, size_t size, Packet& pkt) {
        if (pos >= r_->size()) {
            truncated_ = true;
            return false;
        }
        r_->seek(pos);
        pkt.data.resize(size);
        size_t got = r_->readSome(pkt.data.data(), size);
        if (got < size) {
            truncated_ = true;
            pkt.data.resize(got);
            chunk_ = SIZE_MAX;  // stop after this partial packet
            fragIdx_ = SIZE_MAX;
            inChunk_ = false;
        }
        return got > 0;
    }

    uint32_t samplesInChunk(const Track& t, size_t chunk) {
        uint32_t cn = uint32_t(chunk + 1);
        while (stscIdx_ + 1 < t.stsc.size() && t.stsc[stscIdx_ + 1].firstChunk <= cn) ++stscIdx_;
        return t.stsc.empty() ? 0 : t.stsc[stscIdx_].samplesPerChunk;
    }

    // ---- box parsing ----
    bool nextBox(uint64_t& pos, uint64_t end, Box& b) {
        if (pos + 8 > end) return false;
        r_->seek(pos);
        uint64_t size = r_->u32be();
        b.type = r_->u32be();
        uint64_t hdr = 8;
        if (size == 1) {
            if (pos + 16 > end) return false;
            size = r_->u64be();
            hdr = 16;
        } else if (size == 0) {
            size = end - pos;
        }
        if (size < hdr) throw Error("MP4 file is damaged (invalid box size)");
        b.start = pos;
        b.body = pos + hdr;
        b.end = (size > end - pos) ? end : pos + size;
        pos = b.end;
        return true;
    }

    void parse() {
        uint64_t pos = 0;
        Box b;
        bool haveMoov = false;
        isQuickTime_ = true;  // files without 'ftyp' are classic QuickTime
        while (nextBox(pos, r_->size(), b)) {
            if (b.type == fourcc("ftyp")) {
                isQuickTime_ = false;
                r_->seek(b.body);
                if (b.end - b.body >= 4 && r_->u32be() == fourcc("qt  ")) isQuickTime_ = true;
            } else if (b.type == fourcc("moov") && !haveMoov) {
                parseMoov(b);
                haveMoov = true;
            } else if (b.type == fourcc("moof")) {
                fragmented_ = true;
                moofs_.push_back(b);
            }
        }
        if (!haveMoov)
            throw Error(
                "this MP4/MOV file has no index ('moov' box). The recording was probably interrupted "
                "before it was saved, so the file cannot be read.");
        for (const Box& m : moofs_) parseMoof(m);
        for (auto& t : tracks_) {
            if (t.info.duration <= 0 && t.fragDuration && t.timescale) t.info.duration = double(t.fragDuration) / t.timescale;
            applyEditList(t);
            streams_.push_back(t.info);
            duration_ = std::max(duration_, t.info.duration);
        }
    }

    void parseMoov(const Box& moov) {
        uint64_t pos = moov.body;
        Box b;
        while (nextBox(pos, moov.end, b)) {
            if (b.type == fourcc("trak")) parseTrak(b);
            else if (b.type == fourcc("mvhd")) {
                r_->seek(b.body);
                uint8_t version = r_->u8();
                r_->skip(3 + (version == 1 ? 16 : 8));
                movieTimescale_ = r_->u32be();
            } else if (b.type == fourcc("mvex")) {
                fragmented_ = true;
                parseMvex(b);
            }
            else if (b.type == fourcc("cmov"))
                throw UnsupportedError("compressed QuickTime headers ('cmov') are not supported");
        }
    }

    void parseTrak(const Box& trak) {
        Track t;
        t.info.index = int(tracks_.size());
        uint64_t pos = trak.body;
        Box b;
        while (nextBox(pos, trak.end, b)) {
            if (b.type == fourcc("mdia")) parseMdia(b, t);
            else if (b.type == fourcc("tkhd")) {
                r_->seek(b.body);
                uint8_t version = r_->u8();
                r_->skip(3 + (version == 1 ? 16 : 8));
                t.trackId = r_->u32be();
            } else if (b.type == fourcc("edts")) {
                uint64_t p2 = b.body;
                Box e;
                while (nextBox(p2, b.end, e))
                    if (e.type == fourcc("elst")) parseElst(e, t);
            }
        }

        switch (t.handler) {
            case fourcc("soun"): t.info.type = StreamType::Audio; break;
            case fourcc("vide"): t.info.type = StreamType::Video; break;
            case fourcc("sbtl"):
            case fourcc("subt"):
            case fourcc("text"):
            case fourcc("clcp"): t.info.type = StreamType::Subtitle; break;
            default: t.info.type = StreamType::Other; break;
        }
        if (t.timescale) t.info.duration = double(t.mediaDuration) / t.timescale;
        tracks_.push_back(std::move(t));
    }

    void parseMvex(const Box& mvex) {
        uint64_t pos = mvex.body;
        Box b;
        while (nextBox(pos, mvex.end, b)) {
            if (b.type != fourcc("trex") || b.end - b.body < 24) continue;
            r_->seek(b.body + 4);
            uint32_t id = r_->u32be();
            r_->skip(4);  // default sample description index
            trexDuration_[id] = r_->u32be();
            trexSize_[id] = r_->u32be();
        }
    }

    void parseElst(const Box& b, Track& t) {
        r_->seek(b.body);
        uint8_t version = r_->u8();
        r_->skip(3);
        uint32_t count = r_->u32be();
        int used = 0;
        for (uint32_t i = 0; i < count && i < 64; ++i) {
            uint64_t dur = version == 1 ? r_->u64be() : r_->u32be();
            int64_t media = version == 1 ? int64_t(r_->u64be()) : int64_t(int32_t(r_->u32be()));
            r_->skip(4);  // media rate
            if (media == -1) continue;  // empty edit (a delay); ignored
            if (++used == 1) {
                t.elstMediaTime = media;
                t.elstDuration = dur;
            }
        }
        t.elstUsable = used == 1;
    }

    // Turns a simple edit list into gapless trimming (encoder delay / padding removal).
    void applyEditList(Track& t) {
        if (!t.elstUsable || t.info.type != StreamType::Audio || !t.timescale) return;
        double start = double(t.elstMediaTime) / t.timescale;
        if (t.elstMediaTime > 0 && start < 1.0) t.info.startTrim = start;
        if (t.elstDuration > 0 && movieTimescale_) {
            double play = double(t.elstDuration) / movieTimescale_;
            if (play > 0.5 * t.info.duration) t.info.playDuration = play;
        }
    }

    void parseMoof(const Box& moof) {
        uint64_t pos = moof.body, prevTrafEnd = moof.start;
        int trafIndex = 0;
        Box traf;
        while (nextBox(pos, moof.end, traf)) {
            if (traf.type != fourcc("traf")) continue;
            Track* t = nullptr;
            uint64_t base = moof.start, next = 0;
            bool haveNext = false;
            uint32_t defSize = 0, defDur = 0;
            uint64_t p2 = traf.body;
            Box b;
            while (nextBox(p2, traf.end, b)) {
                if (b.type == fourcc("tfhd")) {
                    r_->seek(b.body);
                    uint32_t flags = r_->u32be() & 0xFFFFFF;
                    uint32_t id = r_->u32be();
                    t = nullptr;
                    for (auto& tr : tracks_)
                        if (tr.trackId == id) t = &tr;
                    auto it = trexSize_.find(id);
                    defSize = it != trexSize_.end() ? it->second : 0;
                    auto itd = trexDuration_.find(id);
                    defDur = itd != trexDuration_.end() ? itd->second : 0;
                    if (flags & 0x1) base = r_->u64be();
                    else if (!(flags & 0x20000) && trafIndex > 0) base = prevTrafEnd;
                    if (flags & 0x2) r_->skip(4);
                    if (flags & 0x8) defDur = r_->u32be();
                    if (flags & 0x10) defSize = r_->u32be();
                } else if (b.type == fourcc("trun") && t) {
                    r_->seek(b.body);
                    uint32_t flags = r_->u32be() & 0xFFFFFF;
                    uint32_t count = r_->u32be();
                    uint64_t offset = haveNext ? next : base;
                    if (flags & 0x1) offset = base + uint64_t(int64_t(int32_t(r_->u32be())));
                    if (flags & 0x4) r_->skip(4);
                    size_t entry = size_t(((flags & 0x100) ? 4 : 0) + ((flags & 0x200) ? 4 : 0) +
                                          ((flags & 0x400) ? 4 : 0) + ((flags & 0x800) ? 4 : 0));
                    std::vector<uint8_t> d = boxBytes(r_->tell(), b.end, uint64_t(count) * entry);
                    for (uint32_t i = 0; i < count; ++i) {
                        const uint8_t* e = d.data() + size_t(i) * entry;
                        t->fragDuration += (flags & 0x100) ? rd32be(e) : defDur;
                        if (flags & 0x100) e += 4;
                        uint32_t size = (flags & 0x200) ? rd32be(e) : defSize;
                        t->frags.push_back({offset, size});
                        offset += size;
                    }
                    next = offset;
                    haveNext = true;
                    prevTrafEnd = offset;
                }
            }
            ++trafIndex;
        }
    }

    void parseMdia(const Box& mdia, Track& t) {
        uint64_t pos = mdia.body;
        Box b;
        while (nextBox(pos, mdia.end, b)) {
            if (b.type == fourcc("mdhd")) {
                r_->seek(b.body);
                uint8_t version = r_->u8();
                r_->skip(3);
                if (version == 1) {
                    r_->skip(16);
                    t.timescale = r_->u32be();
                    t.mediaDuration = r_->u64be();
                } else {
                    r_->skip(8);
                    t.timescale = r_->u32be();
                    t.mediaDuration = r_->u32be();
                }
                uint16_t lang = r_->u16be();
                if (lang >= 0x400 && lang != 0x7FFF) {
                    char l[4] = {char(((lang >> 10) & 31) + 0x60), char(((lang >> 5) & 31) + 0x60),
                                 char((lang & 31) + 0x60), 0};
                    if (std::strcmp(l, "und") != 0) t.info.language = l;
                }
            } else if (b.type == fourcc("hdlr")) {
                r_->seek(b.body + 8);
                t.handler = r_->u32be();
            } else if (b.type == fourcc("minf")) {
                uint64_t p2 = b.body;
                Box c;
                while (nextBox(p2, b.end, c))
                    if (c.type == fourcc("stbl")) parseStbl(c, t);
            }
        }
    }

    std::vector<uint8_t> boxBytes(uint64_t from, uint64_t end, uint64_t want) {
        if (from > end || want > end - from) throw Error("MP4 file is damaged (sample table is cut short)");
        if (want > (uint64_t(1) << 31)) throw Error("MP4 sample table is unreasonably large");
        r_->seek(from);
        return r_->bytes(size_t(want));
    }

    void parseStbl(const Box& stbl, Track& t) {
        uint64_t pos = stbl.body;
        Box b;
        while (nextBox(pos, stbl.end, b)) {
            switch (b.type) {
                case fourcc("stsd"): parseStsd(b, t); break;
                case fourcc("stsc"): {
                    r_->seek(b.body + 4);
                    uint32_t n = r_->u32be();
                    auto d = boxBytes(b.body + 8, b.end, uint64_t(n) * 12);
                    t.stsc.resize(n);
                    for (uint32_t i = 0; i < n; ++i)
                        t.stsc[i] = {rd32be(&d[i * 12]), rd32be(&d[i * 12 + 4])};
                    break;
                }
                case fourcc("stsz"): {
                    r_->seek(b.body + 4);
                    t.constSampleSize = r_->u32be();
                    t.sampleCount = r_->u32be();
                    if (t.constSampleSize == 0) {
                        auto d = boxBytes(b.body + 12, b.end, uint64_t(t.sampleCount) * 4);
                        t.sampleSizes.resize(t.sampleCount);
                        for (uint32_t i = 0; i < t.sampleCount; ++i) t.sampleSizes[i] = rd32be(&d[i * 4]);
                    }
                    break;
                }
                case fourcc("stz2"): {
                    r_->seek(b.body + 7);
                    uint8_t field = r_->u8();
                    t.sampleCount = r_->u32be();
                    if (field != 4 && field != 8 && field != 16) throw Error("MP4 file is damaged (bad stz2 box)");
                    auto d = boxBytes(b.body + 12, b.end, (uint64_t(t.sampleCount) * field + 7) / 8);
                    t.sampleSizes.resize(t.sampleCount);
                    for (uint32_t i = 0; i < t.sampleCount; ++i) {
                        if (field == 16) t.sampleSizes[i] = rd16be(&d[i * 2]);
                        else if (field == 8) t.sampleSizes[i] = d[i];
                        else t.sampleSizes[i] = (i & 1) ? (d[i / 2] & 15) : (d[i / 2] >> 4);
                    }
                    break;
                }
                case fourcc("stco"):
                case fourcc("co64"): {
                    bool is64 = b.type == fourcc("co64");
                    r_->seek(b.body + 4);
                    uint32_t n = r_->u32be();
                    auto d = boxBytes(b.body + 8, b.end, uint64_t(n) * (is64 ? 8 : 4));
                    t.chunkOffsets.resize(n);
                    for (uint32_t i = 0; i < n; ++i) t.chunkOffsets[i] = is64 ? rd64be(&d[i * 8]) : rd32be(&d[i * 4]);
                    break;
                }
                default: break;
            }
        }
    }

    void parseStsd(const Box& stsd, Track& t) {
        r_->seek(stsd.body);
        uint8_t stsdVersion = r_->u8();
        r_->skip(3);
        if (r_->u32be() == 0) return;
        uint64_t pos = stsd.body + 8;
        Box e;
        if (!nextBox(pos, stsd.end, e)) return;
        t.info.codecTag = fourccToString(e.type);
        if (t.handler == fourcc("soun")) parseAudioEntry(e, stsdVersion, t);
        else if (e.type == fourcc("encv")) t.encrypted = true;
    }

    struct AudioExtras {
        uint32_t frma = 0;
        bool littleEndian = false;
        int pcmCBits = 0;
        uint8_t objectType = 0;
    };

    void parseAudioChildren(uint64_t pos, uint64_t end, Track& t, AudioExtras& x) {
        Box c;
        while (nextBox(pos, end, c)) {
            switch (c.type) {
                case fourcc("wave"): parseAudioChildren(c.body, c.end, t, x); break;
                case fourcc("sinf"): parseAudioChildren(c.body, c.end, t, x); break;
                case fourcc("frma"):
                    r_->seek(c.body);
                    if (c.end - c.body >= 4) x.frma = r_->u32be();
                    break;
                case fourcc("enda"):
                    r_->seek(c.body);
                    if (c.end - c.body >= 2) x.littleEndian = r_->u16be() != 0;
                    break;
                case fourcc("pcmC"):
                    if (c.end - c.body >= 6) {
                        r_->seek(c.body + 4);
                        x.littleEndian = (r_->u8() & 1) != 0;
                        x.pcmCBits = r_->u8();
                    }
                    break;
                case fourcc("esds"): parseEsds(c, t, x); break;
                case fourcc("dOps"):
                case fourcc("dfLa"):
                case fourcc("alac"):
                case fourcc("dac3"):
                case fourcc("dec3"):
                    if (t.info.codecPrivate.empty() && c.end - c.body < 4096) {
                        r_->seek(c.body);
                        t.info.codecPrivate = r_->bytes(size_t(c.end - c.body));
                    }
                    break;
                default: break;
            }
        }
    }

    void parseEsds(const Box& b, Track& t, AudioExtras& x) {
        uint64_t end = b.end;
        r_->seek(b.body + 4);
        auto readLen = [&] {
            uint32_t len = 0;
            for (int i = 0; i < 4; ++i) {
                uint8_t v = r_->u8();
                len = (len << 7) | (v & 0x7F);
                if (!(v & 0x80)) break;
            }
            return len;
        };
        if (r_->tell() >= end) return;
        uint8_t tag = r_->u8();
        if (tag == 0x03) {
            readLen();
            r_->skip(2);
            uint8_t flags = r_->u8();
            if (flags & 0x80) r_->skip(2);
            if (flags & 0x40) r_->skip(r_->u8());
            if (flags & 0x20) r_->skip(2);
            if (r_->tell() >= end) return;
            tag = r_->u8();
        }
        if (tag != 0x04) return;
        readLen();
        x.objectType = r_->u8();
        r_->skip(1 + 3 + 4);
        t.info.bitrate = r_->u32be();
        if (r_->tell() >= end) return;
        if (r_->u8() != 0x05) return;
        uint32_t len = readLen();
        if (r_->tell() + len <= end) t.info.codecPrivate = r_->bytes(len);
    }

    void parseAudioEntry(const Box& e, uint8_t stsdVersion, Track& t) {
        StreamInfo& s = t.info;
        r_->seek(e.body + 8);
        uint16_t version = r_->u16be();
        r_->skip(6);  // revision, vendor
        s.channels = r_->u16be();
        int bits = r_->u16be();
        r_->skip(4);  // compression id, packet size
        s.sampleRate = r_->u32be() >> 16;
        uint32_t lpcmFlags = 0;
        if (stsdVersion == 0 && version == 1) {
            r_->skip(16);
        } else if (stsdVersion == 0 && version == 2) {
            r_->skip(4);
            uint64_t rateBits = r_->u64be();
            double rate;
            std::memcpy(&rate, &rateBits, sizeof rate);
            s.sampleRate = uint32_t(std::lround(rate));
            s.channels = uint16_t(r_->u32be());
            r_->skip(4);
            bits = int(r_->u32be());
            lpcmFlags = r_->u32be();
            r_->skip(8);
        }

        AudioExtras x;
        if (r_->tell() < e.end) parseAudioChildren(r_->tell(), e.end, t, x);
        if (x.pcmCBits) bits = x.pcmCBits;

        uint32_t fmt = e.type;
        if (fmt == fourcc("enca")) {
            t.encrypted = true;
            if (x.frma) fmt = x.frma;
        }
        bool le = x.littleEndian;
        auto intPcm = [&](bool littleEndian, bool signed8) {
            switch (bits) {
                case 8: return signed8 ? CodecId::PcmS8 : CodecId::PcmU8;
                case 16: return littleEndian ? CodecId::PcmS16LE : CodecId::PcmS16BE;
                case 24: return littleEndian ? CodecId::PcmS24LE : CodecId::PcmS24BE;
                case 32: return littleEndian ? CodecId::PcmS32LE : CodecId::PcmS32BE;
                default: return CodecId::Unknown;
            }
        };
        auto floatPcm = [&](bool littleEndian) {
            if (bits == 64) return littleEndian ? CodecId::PcmF64LE : CodecId::PcmF64BE;
            if (bits == 32) return littleEndian ? CodecId::PcmF32LE : CodecId::PcmF32BE;
            return CodecId::Unknown;
        };

        CodecId c = CodecId::Unknown;
        switch (fmt) {
            case fourcc("sowt"): c = intPcm(true, true); break;
            case fourcc("twos"):
            case fourcc("NONE"): c = intPcm(false, true); break;
            case fourcc("raw "): c = bits == 16 ? CodecId::PcmS16LE : CodecId::PcmU8; break;
            case fourcc("in24"): c = le ? CodecId::PcmS24LE : CodecId::PcmS24BE; break;
            case fourcc("in32"): c = le ? CodecId::PcmS32LE : CodecId::PcmS32BE; break;
            case fourcc("fl32"): c = le ? CodecId::PcmF32LE : CodecId::PcmF32BE; break;
            case fourcc("fl64"): c = le ? CodecId::PcmF64LE : CodecId::PcmF64BE; break;
            case fourcc("alaw"): c = CodecId::PcmALaw; break;
            case fourcc("ulaw"): c = CodecId::PcmMuLaw; break;
            case fourcc("lpcm"):
                c = (lpcmFlags & 1) ? floatPcm(!(lpcmFlags & 2)) : intPcm(!(lpcmFlags & 2), (lpcmFlags & 4) != 0);
                break;
            case fourcc("ipcm"): c = intPcm(le, true); break;
            case fourcc("fpcm"): c = floatPcm(le); break;
            case fourcc("mp4a"):
                switch (x.objectType) {
                    case 0x69:
                    case 0x6B: c = CodecId::MP3; break;
                    case 0xA5: c = CodecId::AC3; break;
                    case 0xA6: c = CodecId::EAC3; break;
                    case 0xA9: c = CodecId::DTS; break;
                    case 0xAD: c = CodecId::Opus; break;
                    case 0xDD: c = CodecId::Vorbis; break;
                    default: c = CodecId::AAC; break;
                }
                break;
            case fourcc(".mp3"):
            case 0x6D730055: c = CodecId::MP3; break;  // 'ms\0U'
            case fourcc("ac-3"): c = CodecId::AC3; break;
            case fourcc("ec-3"): c = CodecId::EAC3; break;
            case fourcc("Opus"): c = CodecId::Opus; break;
            case fourcc("fLaC"): c = CodecId::FLAC; break;
            case fourcc("alac"): c = CodecId::ALAC; break;
            case fourcc("samr"): c = CodecId::AMR_NB; break;
            case fourcc("sawb"): c = CodecId::AMR_WB; break;
            case fourcc("dtsc"):
            case fourcc("dtsh"):
            case fourcc("dtsl"):
            case fourcc("dtse"): c = CodecId::DTS; break;
            case fourcc("mlpa"): c = CodecId::TrueHD; break;
            case fourcc("ima4"):
            case 0x6D730011: c = CodecId::ADPCM_IMA; break;  // 'ms\0\x11'
            default: break;
        }
        s.codec = c;
        if (isPcm(c)) {
            s.bitsPerSample = uint16_t(pcmBytesPerSample(c) * 8);
            t.pcmFrameBytes = uint32_t(pcmBytesPerSample(c)) * s.channels;
            s.blockAlign = uint16_t(t.pcmFrameBytes);
            s.bitrate = s.sampleRate * t.pcmFrameBytes * 8;
            if (t.pcmFrameBytes == 0) s.codec = CodecId::Unknown;
        } else {
            s.bitsPerSample = 0;
        }
        if (t.encrypted) s.codecTag += " (encrypted)";
    }

    std::unique_ptr<FileReader> r_;
    std::vector<Track> tracks_;
    bool fragmented_ = false;
    std::vector<Box> moofs_;
    uint32_t movieTimescale_ = 0;
    std::map<uint32_t, uint32_t> trexSize_;      // track ID -> default sample size
    std::map<uint32_t, uint32_t> trexDuration_;  // track ID -> default sample duration
    size_t fragIdx_ = 0;
    bool isQuickTime_ = false;

    // read state
    size_t chunk_ = 0;
    size_t stscIdx_ = 0;
    uint32_t sampleIdx_ = 0;
    bool inChunk_ = false;
    uint64_t chunkPos_ = 0;
    uint64_t chunkRemain_ = 0;
    uint32_t samplesLeft_ = 0;
};

}  // namespace

std::unique_ptr<Demuxer> createMp4Demuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<Mp4Demuxer>(std::move(reader));
}

}  // namespace ac
