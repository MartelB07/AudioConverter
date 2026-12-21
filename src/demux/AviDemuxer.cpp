// AVI reader (RIFF AVI, including OpenDML "AVIX" extensions for files over 1 GB).
//
// Packets are found by scanning the 'movi' lists in file order, which works without
// relying on the optional index and naturally handles 'rec ' groups and AVIX segments.
#include <algorithm>
#include <cstring>

#include "demux/Demuxer.h"
#include "demux/WaveFormat.h"

namespace ac {

namespace {

constexpr uint32_t kRIFF = fourcc("RIFF");
constexpr uint32_t kLIST = fourcc("LIST");

class AviDemuxer : public Demuxer {
public:
    explicit AviDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parseHeader(); }

    const char* formatName() const override { return "AVI"; }

    bool readPacket(Packet& pkt) override {
        for (;;) {
            while (!ends_.empty() && pos_ + 8 > ends_.back()) ends_.pop_back();
            uint64_t limit = ends_.empty() ? r_->size() : ends_.back();
            if (pos_ + 8 > limit) return false;  // only reachable at top level: end of file

            r_->seek(pos_);
            uint8_t id[4];
            r_->read(id, 4);
            uint64_t size = r_->u32le();
            uint64_t body = pos_ + 8;
            if (size > limit - body) {
                truncated_ = true;
                size = limit - body;
            }
            uint64_t next = body + size + (size & 1);
            uint32_t idv = rd32be(id);

            if (idv == kRIFF || idv == kLIST) {
                if (size >= 4) {
                    uint32_t type = r_->fourccBE();
                    bool descend = (idv == kRIFF && (type == fourcc("AVI ") || type == fourcc("AVIX"))) ||
                                   (idv == kLIST && (type == fourcc("movi") || type == fourcc("rec ")));
                    if (descend) {
                        ends_.push_back(std::min(body + size, r_->size()));
                        pos_ = body + 4;
                        continue;
                    }
                }
                pos_ = next;
                continue;
            }

            pos_ = next;
            bool digits = id[0] >= '0' && id[0] <= '9' && id[1] >= '0' && id[1] <= '9';
            if (digits && id[2] == 'w' && id[3] == 'b' && (id[0] - '0') * 10 + (id[1] - '0') == selected_) {
                pkt.data.resize(size_t(size));
                size_t got = r_->readSome(pkt.data.data(), pkt.data.size());
                if (got < pkt.data.size()) {
                    truncated_ = true;
                    pkt.data.resize(got);
                }
                if (!pkt.data.empty()) return true;
            }
        }
    }

    double progress() const override { return r_->size() ? std::min(1.0, double(pos_) / double(r_->size())) : 1.0; }

private:
    void parseHeader() {
        r_->seek(12);
        uint64_t riffEnd = r_->size();
        while (r_->tell() + 12 <= riffEnd) {
            uint64_t start = r_->tell();
            uint32_t id = r_->fourccBE();
            uint64_t size = r_->u32le();
            uint64_t body = start + 8;
            if (id == kLIST && size >= 4 && r_->fourccBE() == fourcc("hdrl")) {
                parseHdrl(body + 4, std::min(body + size, r_->size()));
                break;
            }
            r_->seek(body + size + (size & 1));
        }
        if (streams_.empty()) throw Error("AVI file has no stream headers (the file may be damaged)");
        for (const auto& s : streams_) duration_ = std::max(duration_, s.duration);
        r_->seek(0);
        pos_ = 0;
    }

    void parseHdrl(uint64_t pos, uint64_t end) {
        while (pos + 8 <= end) {
            r_->seek(pos);
            uint32_t id = r_->fourccBE();
            uint64_t size = r_->u32le();
            uint64_t body = pos + 8;
            if (id == kLIST && size >= 4 && r_->fourccBE() == fourcc("strl"))
                parseStrl(body + 4, std::min(body + size, end));
            pos = body + size + (size & 1);
        }
    }

    void parseStrl(uint64_t pos, uint64_t end) {
        StreamInfo s;
        s.index = int(streams_.size());
        uint32_t fccType = 0, scale = 0, rate = 0, length = 0;
        while (pos + 8 <= end) {
            r_->seek(pos);
            uint32_t id = r_->fourccBE();
            uint64_t size = r_->u32le();
            uint64_t body = pos + 8;
            size_t readable = size_t(std::min<uint64_t>(std::min<uint64_t>(size, end - body), 1 << 20));
            if (id == fourcc("strh") && readable >= 36) {
                auto h = r_->bytes(readable);
                fccType = rd32be(h.data());
                scale = rd32le(h.data() + 20);
                rate = rd32le(h.data() + 24);
                length = rd32le(h.data() + 32);
                s.language.clear();
            } else if (id == fourcc("strf")) {
                auto f = r_->bytes(readable);
                if (fccType == fourcc("auds")) {
                    s.type = StreamType::Audio;
                    parseWaveFormatEx(f.data(), f.size(), s);
                } else if (fccType == fourcc("vids")) {
                    s.type = StreamType::Video;
                    if (f.size() >= 20) s.codecTag = fourccToString(rd32be(f.data() + 16));
                } else if (fccType == fourcc("txts")) {
                    s.type = StreamType::Subtitle;
                }
            }
            pos = body + size + (size & 1);
        }
        if (s.type == StreamType::Other) {
            if (fccType == fourcc("auds")) s.type = StreamType::Audio;
            else if (fccType == fourcc("vids")) s.type = StreamType::Video;
        }
        if (rate) s.duration = double(length) * double(scale) / double(rate);
        streams_.push_back(s);
    }

    std::unique_ptr<FileReader> r_;
    uint64_t pos_ = 0;
    std::vector<uint64_t> ends_;  // end offsets of the RIFF/LIST containers we are inside
};

}  // namespace

std::unique_ptr<Demuxer> createAviDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<AviDemuxer>(std::move(reader));
}

}  // namespace ac
