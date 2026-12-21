// MPEG transport stream reader (.ts, .m2ts/.mts with 192-byte packets, 204-byte packets).
//
// Reads PAT/PMT to find streams, then reassembles PES packets for the selected stream
// and hands their payload (an elementary byte stream: ADTS AAC, MPEG audio, ...) to the
// decoder, which finds frame boundaries itself.
#include <algorithm>
#include <cstring>
#include <map>

#include "demux/Demuxer.h"

namespace ac {

namespace {

constexpr size_t kProbeBytes = 16 * 1024 * 1024;

struct PidInfo {
    int stream = -1;
    std::vector<uint8_t> probe;  // first payload bytes, for reading codec parameters
    int64_t firstPts = -1, lastPts = -1;
};

class TsDemuxer : public Demuxer {
public:
    explicit TsDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) {
        detectPacketSize();
        scan();
    }

    const char* formatName() const override { return "MPEG-TS"; }

    void selectStream(int index) override {
        selected_ = index;
        selectedPid_ = pids_.at(size_t(index));
        pos_ = start_;
        pes_.clear();
        inPes_ = false;
    }

    bool readPacket(Packet& pkt) override {
        uint8_t p[204];
        while (true) {
            if (pos_ + packetSize_ > r_->size()) {  // end of file (a final partial packet is ignored)
                pos_ = r_->size();
                return finishPes(pkt);
            }
            r_->seek(pos_);
            r_->read(p, packetSize_);
            const uint8_t* ts = p + prefix_;
            if (ts[0] != 0x47) {
                if (!resync()) return finishPes(pkt);
                continue;
            }
            pos_ += packetSize_;
            int pid = ((ts[1] & 0x1F) << 8) | ts[2];
            if (pid != selectedPid_) continue;
            if ((ts[3] >> 6) != 0) {
                throw UnsupportedError("this transport stream is encrypted (scrambled) and cannot be converted");
            }
            bool pusi = ts[1] & 0x40;
            const uint8_t* payload;
            size_t len;
            if (!payloadOf(ts, payload, len)) continue;
            if (pusi) {
                bool had = inPes_ && !pes_.empty();
                std::vector<uint8_t> done;
                if (had) done = takePes();
                startPes(payload, len);
                if (had && !done.empty()) {
                    pkt.data = std::move(done);
                    return true;
                }
            } else if (inPes_) {
                pes_.insert(pes_.end(), payload, payload + len);
            }
        }
    }

    double progress() const override { return r_->size() ? std::min(1.0, double(pos_) / double(r_->size())) : 1.0; }

private:
    void detectPacketSize() {
        uint8_t b[1024];
        size_t n = r_->readSome(b, sizeof b);
        struct Opt {
            size_t size, prefix;
        } opts[] = {{188, 0}, {192, 4}, {204, 0}};
        for (const auto& o : opts) {
            for (size_t off = 0; off < o.size; ++off) {
                bool ok = true;
                int checked = 0;
                for (size_t q = off + o.prefix; q < n; q += o.size, ++checked)
                    if (b[q] != 0x47) {
                        ok = false;
                        break;
                    }
                if (ok && checked >= 3) {
                    packetSize_ = o.size;
                    prefix_ = o.prefix;
                    start_ = off;
                    return;
                }
            }
        }
        throw Error("not a valid MPEG transport stream");
    }

    static bool payloadOf(const uint8_t* ts, const uint8_t*& payload, size_t& len) {
        int afc = (ts[3] >> 4) & 3;
        size_t off = 4;
        if (afc == 0 || afc == 2) return false;
        if (afc == 3) off += 1 + size_t(ts[4]);
        if (off >= 188) return false;
        payload = ts + off;
        len = 188 - off;
        return true;
    }

    // Returns header length of a PES packet (0 if not a valid PES start).
    static size_t pesHeaderLength(const uint8_t* p, size_t n, int64_t* pts) {
        if (n < 9 || p[0] != 0 || p[1] != 0 || p[2] != 1) return 0;
        uint8_t sid = p[3];
        if (sid == 0xBC || sid == 0xBE || sid == 0xBF || sid == 0xF0 || sid == 0xF1 || sid == 0xFF || sid == 0xF2 ||
            sid == 0xF8)
            return 6;
        if ((p[6] & 0xC0) != 0x80) return 6;  // MPEG-1 style header: not expected for TS audio
        size_t hl = 9 + size_t(p[8]);
        if (pts && (p[7] & 0x80) && n >= 14) {
            *pts = (int64_t(p[9] & 0x0E) << 29) | (int64_t(p[10]) << 22) | (int64_t(p[11] & 0xFE) << 14) |
                   (int64_t(p[12]) << 7) | (p[13] >> 1);
        }
        return hl <= n ? hl : 0;
    }

    void startPes(const uint8_t* p, size_t n) {
        pes_.assign(p, p + n);
        inPes_ = true;
    }

    std::vector<uint8_t> takePes() {
        std::vector<uint8_t> out;
        size_t hl = pesHeaderLength(pes_.data(), pes_.size(), nullptr);
        if (hl && hl < pes_.size()) out.assign(pes_.begin() + long(hl), pes_.end());
        pes_.clear();
        inPes_ = false;
        return out;
    }

    bool finishPes(Packet& pkt) {
        if (inPes_ && !pes_.empty()) {
            pkt.data = takePes();
            if (!pkt.data.empty()) return true;
        }
        return false;
    }

    bool resync() {
        uint8_t b[4096];
        uint64_t p = pos_ + 1;
        while (p + packetSize_ * 2 < r_->size()) {
            r_->seek(p);
            size_t n = r_->readSome(b, sizeof b);
            for (size_t i = 0; i + prefix_ < n; ++i) {
                if (b[i + prefix_] != 0x47) continue;
                uint8_t c;
                r_->seek(p + i + prefix_ + packetSize_);
                if (r_->readSome(&c, 1) == 1 && c == 0x47) {
                    pos_ = p + i;
                    truncated_ = true;
                    return true;
                }
            }
            p += n;
        }
        pos_ = r_->size();
        return false;
    }

    // ---- initial scan: PAT, PMT, codec probing, duration ----
    void scan() {
        std::map<int, bool> pmtPids;
        std::map<int, std::vector<uint8_t>> pesProbe;
        bool havePmt = false;
        uint8_t p[204];
        uint64_t pos = start_;
        uint64_t limit = std::min<uint64_t>(r_->size(), start_ + kProbeBytes);
        while (pos + packetSize_ <= limit) {
            r_->seek(pos);
            r_->read(p, packetSize_);
            pos += packetSize_;
            const uint8_t* ts = p + prefix_;
            if (ts[0] != 0x47) continue;
            int pid = ((ts[1] & 0x1F) << 8) | ts[2];
            bool pusi = ts[1] & 0x40;
            const uint8_t* pl;
            size_t len;
            if (!payloadOf(ts, pl, len)) continue;
            if (pid == 0 && pusi) {
                parsePat(pl, len, pmtPids);
            } else if (pmtPids.count(pid) && pusi) {
                if (parsePmt(pl, len)) havePmt = true;
            } else if (havePmt) {
                auto it = pidIndex_.find(pid);
                if (it == pidIndex_.end()) continue;
                PidInfo& info = it->second;
                if (pusi) {
                    int64_t pts = -1;
                    size_t hl = pesHeaderLength(pl, len, &pts);
                    if (pts >= 0 && info.firstPts < 0) info.firstPts = pts;
                    if (hl && info.probe.size() < 8192) info.probe.insert(info.probe.end(), pl + hl, pl + len);
                } else if (!info.probe.empty() && info.probe.size() < 8192) {
                    info.probe.insert(info.probe.end(), pl, pl + len);
                }
                bool allProbed = true;
                for (auto& [k, v] : pidIndex_)
                    if (streams_[size_t(v.stream)].type == StreamType::Audio && v.probe.size() < 4096) allProbed = false;
                if (allProbed) break;
            }
        }
        if (!havePmt) throw Error("could not find the stream list (PMT) in this transport stream");

        for (auto& [pid, info] : pidIndex_) probeCodec(streams_[size_t(info.stream)], info.probe);
        computeDuration();
        pos_ = start_;
    }

    void parsePat(const uint8_t* p, size_t n, std::map<int, bool>& pmtPids) {
        size_t ptr = p[0];
        if (1 + ptr + 8 > n) return;
        const uint8_t* s = p + 1 + ptr;
        if (s[0] != 0x00) return;
        size_t secLen = ((s[1] & 0x0F) << 8) | s[2];
        size_t end = std::min(n - 1 - ptr, 3 + secLen) - 4;  // minus CRC
        for (size_t i = 8; i + 4 <= end; i += 4) {
            int prog = (s[i] << 8) | s[i + 1];
            int pid = ((s[i + 2] & 0x1F) << 8) | s[i + 3];
            if (prog != 0) pmtPids[pid] = true;
        }
    }

    bool parsePmt(const uint8_t* p, size_t n) {
        size_t ptr = p[0];
        if (1 + ptr + 12 > n) return false;
        const uint8_t* s = p + 1 + ptr;
        if (s[0] != 0x02) return false;
        size_t secLen = ((s[1] & 0x0F) << 8) | s[2];
        size_t end = std::min(n - 1 - ptr, 3 + secLen);
        if (end < 4) return false;
        end -= 4;
        size_t progInfo = ((s[10] & 0x0F) << 8) | s[11];
        size_t i = 12 + progInfo;
        bool added = false;
        while (i + 5 <= end) {
            int type = s[i];
            int pid = ((s[i + 1] & 0x1F) << 8) | s[i + 2];
            size_t esLen = ((s[i + 3] & 0x0F) << 8) | s[i + 4];
            const uint8_t* desc = s + i + 5;
            size_t descLen = std::min(esLen, end - (i + 5));
            if (!pidIndex_.count(pid)) {
                addStream(type, pid, desc, descLen);
                added = true;
            }
            i += 5 + esLen;
        }
        return added || !pidIndex_.empty();
    }

    void addStream(int type, int pid, const uint8_t* desc, size_t descLen) {
        StreamInfo s;
        s.index = int(streams_.size());
        char tag[32];
        std::snprintf(tag, sizeof tag, "type 0x%02X", type);
        s.codecTag = tag;
        uint32_t reg = 0;
        bool ac3Desc = false, eac3Desc = false, dtsDesc = false, subDesc = false;
        for (size_t i = 0; i + 2 <= descLen;) {
            uint8_t dt = desc[i], dl = desc[i + 1];
            if (i + 2 + dl > descLen) break;
            const uint8_t* d = desc + i + 2;
            if (dt == 0x0A && dl >= 3) s.language.assign(reinterpret_cast<const char*>(d), 3);
            if (dt == 0x05 && dl >= 4) reg = rd32be(d);
            if (dt == 0x6A) ac3Desc = true;
            if (dt == 0x7A) eac3Desc = true;
            if (dt == 0x7B) dtsDesc = true;
            if (dt == 0x56 || dt == 0x59) subDesc = true;
            i += 2 + dl;
        }
        bool hdmv = reg == fourcc("HDMV") || packetSize_ == 192;
        s.type = StreamType::Other;
        auto audio = [&](CodecId c) {
            s.type = StreamType::Audio;
            s.codec = c;
        };
        switch (type) {
            case 0x01: case 0x02: case 0x10: case 0x1B: case 0x24: case 0xEA: case 0x42: case 0xD1: case 0x33:
                s.type = StreamType::Video;
                s.codecTag = type == 0x1B ? "H.264" : type == 0x24 ? "HEVC" : type == 0x33 ? "VVC"
                           : type == 0x10 ? "MPEG-4 video" : type == 0xEA ? "VC-1" : type == 0x42 ? "AVS"
                           : type == 0xD1 ? "Dirac" : "MPEG-2 video";
                break;
            case 0x03: audio(CodecId::MP2); break;
            case 0x04: audio(CodecId::MP2); break;
            case 0x0F: audio(CodecId::AAC); break;
            case 0x11: audio(CodecId::Unknown); s.codecTag = "AAC-LATM"; break;
            case 0x81: audio(CodecId::AC3); break;
            case 0x87: audio(CodecId::EAC3); break;
            case 0x80:
                if (hdmv) { audio(CodecId::Unknown); s.codecTag = "Blu-ray LPCM"; }
                else s.type = StreamType::Video;
                break;
            case 0x82: case 0x85: case 0x86: case 0xA2: if (hdmv) audio(CodecId::DTS); break;
            case 0x83: if (hdmv) audio(CodecId::TrueHD); break;
            case 0x84: case 0xA1: if (hdmv) audio(CodecId::EAC3); break;
            case 0x90: case 0x91: case 0x92: if (hdmv) s.type = StreamType::Subtitle; break;
            case 0x06:
                if (ac3Desc || reg == fourcc("AC-3")) audio(CodecId::AC3);
                else if (eac3Desc || reg == fourcc("EAC3")) audio(CodecId::EAC3);
                else if (dtsDesc || reg == fourcc("DTS1") || reg == fourcc("DTS2") || reg == fourcc("DTS3")) audio(CodecId::DTS);
                else if (reg == fourcc("Opus")) { audio(CodecId::Unknown); s.codecTag = "Opus-in-TS"; }
                else if (subDesc) s.type = StreamType::Subtitle;
                break;
            default: break;
        }
        PidInfo info;
        info.stream = s.index;
        pidIndex_[pid] = info;
        pids_.push_back(pid);
        streams_.push_back(s);
    }

    void probeCodec(StreamInfo& s, const std::vector<uint8_t>& d) {
        if (s.type != StreamType::Audio) return;
        static const int aacRates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350};
        for (size_t i = 0; i + 7 <= d.size(); ++i) {
            if (s.codec == CodecId::AC3 && d[i] == 0x0B && i + 8 <= d.size() && d[i + 1] == 0x77 && (d[i + 4] >> 6) < 3) {
                static const uint32_t rates[3] = {48000, 44100, 32000};
                static const int chans[8] = {2, 1, 2, 3, 3, 4, 4, 5};
                s.sampleRate = rates[d[i + 4] >> 6];
                int acmod = d[i + 6] >> 5;
                int bitpos = 3 + ((acmod & 1) && acmod != 1 ? 2 : 0) + ((acmod & 4) ? 2 : 0) + (acmod == 2 ? 2 : 0);
                uint32_t bits = (uint32_t(d[i + 6]) << 8) | d[i + 7];
                s.channels = uint16_t(chans[acmod] + ((bits >> (15 - bitpos)) & 1));
                return;
            }
            if (d[i] != 0xFF) continue;
            if (s.codec == CodecId::AAC && (d[i + 1] & 0xF6) == 0xF0) {
                int sf = (d[i + 2] >> 2) & 15;
                if (sf >= 13) continue;
                s.sampleRate = uint32_t(aacRates[sf]);
                int ch = ((d[i + 2] & 1) << 2) | (d[i + 3] >> 6);
                s.channels = uint16_t(ch == 7 ? 8 : ch);
                return;
            }
            if ((s.codec == CodecId::MP2 || s.codec == CodecId::MP3) && (d[i + 1] & 0xE0) == 0xE0) {
                int ver = (d[i + 1] >> 3) & 3, layer = (d[i + 1] >> 1) & 3, rateIdx = (d[i + 2] >> 2) & 3;
                if (ver == 1 || layer == 0 || rateIdx == 3) continue;
                static const int base[3] = {44100, 48000, 32000};
                s.sampleRate = uint32_t(base[rateIdx] >> (ver == 3 ? 0 : ver == 2 ? 1 : 2));
                s.channels = uint16_t((d[i + 3] >> 6) == 3 ? 1 : 2);
                s.codec = layer == 1 ? CodecId::MP3 : layer == 2 ? CodecId::MP2 : CodecId::MP1;
                return;
            }
        }
    }

    void computeDuration() {
        // Last PTS: scan backwards through the final few MB for PES starts with a PTS.
        uint64_t tailStart = r_->size() > 4 * 1024 * 1024 ? r_->size() - 4 * 1024 * 1024 : start_;
        tailStart = start_ + ((tailStart - start_) / packetSize_) * packetSize_;
        uint8_t p[204];
        for (uint64_t pos = tailStart; pos + packetSize_ <= r_->size(); pos += packetSize_) {
            r_->seek(pos);
            r_->read(p, packetSize_);
            const uint8_t* ts = p + prefix_;
            if (ts[0] != 0x47 || !(ts[1] & 0x40)) continue;
            int pid = ((ts[1] & 0x1F) << 8) | ts[2];
            auto it = pidIndex_.find(pid);
            if (it == pidIndex_.end()) continue;
            const uint8_t* pl;
            size_t len;
            if (!payloadOf(ts, pl, len)) continue;
            int64_t pts = -1;
            pesHeaderLength(pl, len, &pts);
            if (pts >= 0) it->second.lastPts = pts;
        }
        for (auto& [pid, info] : pidIndex_) {
            if (info.firstPts >= 0 && info.lastPts > info.firstPts) {
                double d = double(info.lastPts - info.firstPts) / 90000.0;
                streams_[size_t(info.stream)].duration = d;
                duration_ = std::max(duration_, d);
            }
        }
    }

    std::unique_ptr<FileReader> r_;
    size_t packetSize_ = 188, prefix_ = 0;
    uint64_t start_ = 0, pos_ = 0;
    std::map<int, PidInfo> pidIndex_;
    std::vector<int> pids_;  // stream index -> PID
    int selectedPid_ = -1;
    std::vector<uint8_t> pes_;
    bool inPes_ = false;
};

}  // namespace

std::unique_ptr<Demuxer> createTsDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<TsDemuxer>(std::move(reader));
}

}  // namespace ac
