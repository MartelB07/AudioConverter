// Ogg reader (.ogg, .oga, .ogv, .opus): Vorbis, Opus and FLAC streams.
//
// Header packets are collected during open() and passed to the decoder as codecPrivate
// (Vorbis: Xiph-laced 3 headers; Opus: OpusHead; FLAC: "fLaC" + STREAMINFO).
#include <algorithm>
#include <cstring>
#include <deque>
#include <map>

#include "decode/XiphLacing.h"
#include "demux/Demuxer.h"

namespace ac {

namespace {

struct Page {
    uint8_t flags = 0;
    int64_t granule = -1;
    uint32_t serial = 0;
    std::vector<uint8_t> lacing;
    std::vector<uint8_t> data;
    uint64_t next = 0;  // offset of the following page
};

struct LogicalStream {
    uint32_t serial = 0;
    int index = 0;
    int headersNeeded = 0;  // -1: FLAC with unknown header count
    int headersSeen = 0;
    std::vector<std::vector<uint8_t>> headers;
    std::vector<uint8_t> partial;
    int preSkip = 0;
};

class OggDemuxer : public Demuxer {
public:
    explicit OggDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parse(); }

    const char* formatName() const override { return "Ogg"; }

    void selectStream(int index) override {
        selected_ = index;
        for (auto& [serial, ls] : logical_)
            if (ls.index == index) selectedSerial_ = serial;
        auto& ls = logical_[selectedSerial_];
        ls.partial.clear();
        skipHeaders_ = ls.headersSeen;
        queue_.clear();
        pos_ = 0;
    }

    bool readPacket(Packet& pkt) override {
        for (;;) {
            if (!queue_.empty()) {
                pkt.data = std::move(queue_.front());
                queue_.pop_front();
                return true;
            }
            Page pg;
            if (!readPage(pos_, pg)) return false;
            pos_ = pg.next;
            if (pg.serial != selectedSerial_) continue;
            LogicalStream& ls = logical_[selectedSerial_];
            assemble(ls, pg, [&](std::vector<uint8_t>&& packet) {
                if (skipHeaders_ > 0) {
                    --skipHeaders_;
                    return;
                }
                queue_.push_back(std::move(packet));
            });
        }
    }

    double progress() const override { return r_->size() ? std::min(1.0, double(pos_) / double(r_->size())) : 1.0; }

private:
    // Reads the page at or after `at`; resynchronises on "OggS" if needed.
    bool readPage(uint64_t at, Page& pg) {
        uint64_t p = at;
        uint8_t h[27];
        for (;;) {
            if (p + 27 > r_->size()) return false;
            r_->seek(p);
            r_->read(h, 27);
            if (std::memcmp(h, "OggS", 4) == 0 && h[4] == 0) break;
            // resync
            uint8_t buf[4096];
            uint64_t q = p + 1;
            bool found = false;
            while (q + 4 <= r_->size() && !found) {
                r_->seek(q);
                size_t n = r_->readSome(buf, sizeof buf);
                if (n < 4) break;
                for (size_t i = 0; i + 4 <= n; ++i)
                    if (std::memcmp(buf + i, "OggS", 4) == 0) {
                        q += i;
                        found = true;
                        break;
                    }
                if (!found) q += n - 3;
            }
            if (!found) return false;
            truncated_ = true;
            p = q;
        }
        pg.flags = h[5];
        pg.granule = int64_t(rd64le(h + 6));
        pg.serial = rd32le(h + 14);
        int nseg = h[26];
        pg.lacing.resize(size_t(nseg));
        if (r_->readSome(pg.lacing.data(), size_t(nseg)) != size_t(nseg)) return false;
        size_t total = 0;
        for (uint8_t l : pg.lacing) total += l;
        pg.data.resize(total);
        size_t got = r_->readSome(pg.data.data(), total);
        if (got < total) {
            truncated_ = true;
            pg.data.resize(got);
        }
        pg.next = p + 27 + size_t(nseg) + total;
        return true;
    }

    template <typename F>
    void assemble(LogicalStream& ls, const Page& pg, F&& emit) {
        size_t off = 0;
        if (!(pg.flags & 1)) ls.partial.clear();  // not a continuation: drop any stale partial packet
        for (uint8_t l : pg.lacing) {
            if (off + l > pg.data.size()) break;
            ls.partial.insert(ls.partial.end(), pg.data.begin() + long(off), pg.data.begin() + long(off + l));
            off += l;
            if (l < 255) {
                emit(std::move(ls.partial));
                ls.partial.clear();
            }
        }
    }

    void parse() {
        uint64_t p = 0;
        Page pg;
        int pages = 0;
        bool pastBos = false;  // all beginning-of-stream pages come first
        while (pages < 4000 && readPage(p, pg)) {
            ++pages;
            p = pg.next;
            if (!(pg.flags & 2)) pastBos = true;
            if (pg.flags & 2) {  // BOS: new logical stream
                LogicalStream ls;
                ls.serial = pg.serial;
                ls.index = int(streams_.size());
                logical_[pg.serial] = ls;
                StreamInfo s;
                s.index = ls.index;
                streams_.push_back(s);
            }
            auto it = logical_.find(pg.serial);
            if (it == logical_.end()) continue;
            LogicalStream& ls = it->second;
            assemble(ls, pg, [&](std::vector<uint8_t>&& packet) { onHeaderPacket(ls, std::move(packet)); });
            if (pastBos && allHeadersDone()) break;
        }
        if (streams_.empty()) throw Error("no streams found in this Ogg file");
        for (auto& [serial, ls] : logical_) {
            StreamInfo& s = streams_[size_t(ls.index)];
            if (s.codec == CodecId::Vorbis) s.codecPrivate = joinXiphLacing(ls.headers);
            ls.partial.clear();
        }
        computeDurations();
        pos_ = 0;
    }

    bool allHeadersDone() const {
        for (const auto& [serial, ls] : logical_) {
            const StreamInfo& s = streams_[size_t(ls.index)];
            if (s.type == StreamType::Audio && (ls.headersNeeded < 0 || ls.headersSeen < ls.headersNeeded)) return false;
        }
        return !logical_.empty();
    }

    void onHeaderPacket(LogicalStream& ls, std::vector<uint8_t>&& p) {
        StreamInfo& s = streams_[size_t(ls.index)];
        if (ls.headersSeen == 0) {
            identify(ls, s, p);
            ls.headersSeen = 1;
            if (s.codec == CodecId::Vorbis) ls.headers.push_back(std::move(p));
            return;
        }
        if (ls.headersNeeded == -1) {  // FLAC with unknown header count: stop at the first audio frame
            if (p.size() >= 2 && p[0] == 0xFF && (p[1] & 0xFE) == 0xF8) {
                ls.headersNeeded = ls.headersSeen;
                return;  // this packet is audio; it will be read again later
            }
            ++ls.headersSeen;
            return;
        }
        if (ls.headersSeen < ls.headersNeeded) {
            ++ls.headersSeen;
            if (s.codec == CodecId::Vorbis) ls.headers.push_back(std::move(p));
        }
    }

    void identify(LogicalStream& ls, StreamInfo& s, const std::vector<uint8_t>& p) {
        auto is = [&](const char* magic, size_t n) { return p.size() >= n && std::memcmp(p.data(), magic, n) == 0; };
        if (is("\x01vorbis", 7) && p.size() >= 16) {
            s.type = StreamType::Audio;
            s.codec = CodecId::Vorbis;
            s.codecTag = "vorbis";
            s.channels = p[11];
            s.sampleRate = rd32le(&p[12]);
            ls.headersNeeded = 3;
        } else if (is("OpusHead", 8) && p.size() >= 19) {
            s.type = StreamType::Audio;
            s.codec = CodecId::Opus;
            s.codecTag = "opus";
            s.channels = p[9];
            s.sampleRate = 48000;
            s.codecPrivate = p;
            ls.preSkip = rd16le(&p[10]);
            ls.headersNeeded = 2;
        } else if (is("\x7F" "FLAC", 5) && p.size() >= 13) {
            s.type = StreamType::Audio;
            s.codec = CodecId::FLAC;
            s.codecTag = "flac";
            int n = rd16be(&p[7]);
            ls.headersNeeded = n ? 1 + n : -1;
            s.codecPrivate.assign(p.begin() + 9, p.end());
            if (s.codecPrivate.size() >= 4 + 4 + 18) {
                const uint8_t* si = &s.codecPrivate[8];
                s.sampleRate = (uint32_t(si[10]) << 12) | (uint32_t(si[11]) << 4) | (si[12] >> 4);
                s.channels = uint16_t(((si[12] >> 1) & 7) + 1);
            }
        } else if (is("\x80theora", 7)) {
            s.type = StreamType::Video;
            s.codecTag = "theora";
        } else if (is("Speex   ", 8)) {
            s.type = StreamType::Audio;
            s.codecTag = "speex";
        } else if (is("\x80kate", 5)) {
            s.type = StreamType::Subtitle;
            s.codecTag = "kate";
        } else if (is("fishead", 7)) {
            s.codecTag = "skeleton";
        } else {
            s.codecTag = "unknown";
        }
    }

    void computeDurations() {
        // The last page of each stream holds its final granule position.
        uint64_t size = r_->size();
        uint64_t start = size > (256u << 10) ? size - (256u << 10) : 0;
        std::vector<uint8_t> tail(size_t(size - start));
        r_->seek(start);
        tail.resize(r_->readSome(tail.data(), tail.size()));
        for (size_t i = 0; i + 27 <= tail.size(); ++i) {
            if (std::memcmp(&tail[i], "OggS", 4) != 0) continue;
            int64_t granule = int64_t(rd64le(&tail[i + 6]));
            uint32_t serial = rd32le(&tail[i + 14]);
            auto it = logical_.find(serial);
            if (it == logical_.end() || granule < 0) continue;
            StreamInfo& s = streams_[size_t(it->second.index)];
            if (!s.sampleRate) continue;
            double d = double(granule - (s.codec == CodecId::Opus ? it->second.preSkip : 0)) / s.sampleRate;
            if (d > s.duration) s.duration = d;
            duration_ = std::max(duration_, s.duration);
        }
        // The final granule position is the exact sample count: use it to trim the
        // encoder's end padding (gapless playback, as other players do).
        for (auto& s : streams_)
            if (s.type == StreamType::Audio && s.duration > 0) s.playDuration = s.duration;
    }

    std::unique_ptr<FileReader> r_;
    std::map<uint32_t, LogicalStream> logical_;
    uint32_t selectedSerial_ = 0;
    int skipHeaders_ = 0;
    std::deque<std::vector<uint8_t>> queue_;
    uint64_t pos_ = 0;
};

}  // namespace

std::unique_ptr<Demuxer> createOggDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<OggDemuxer>(std::move(reader));
}

}  // namespace ac
