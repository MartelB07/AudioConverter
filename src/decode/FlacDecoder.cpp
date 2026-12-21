// FLAC decoder (https://xiph.org/flac/format.html).
//
// Works on a byte buffer, finding frames by their sync code and verifying both the
// header CRC-8 and frame CRC-16, so it handles whole-frame packets (MKV, MP4, Ogg)
// and raw .flac byte streams alike.
#include <algorithm>
#include <cstring>

#include "core/BitReader.h"
#include "decode/Decoder.h"

namespace ac {

namespace {

uint8_t crc8(const uint8_t* p, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = uint8_t((c & 0x80) ? (c << 1) ^ 0x07 : (c << 1));
    }
    return c;
}

uint16_t crc16(const uint8_t* p, size_t n) {
    static uint16_t table[256];
    static bool init = [] {
        for (int i = 0; i < 256; ++i) {
            uint16_t c = uint16_t(i << 8);
            for (int b = 0; b < 8; ++b) c = uint16_t((c & 0x8000) ? (c << 1) ^ 0x8005 : (c << 1));
            table[i] = c;
        }
        return true;
    }();
    (void)init;
    uint16_t c = 0;
    for (size_t i = 0; i < n; ++i) c = uint16_t((c << 8) ^ table[((c >> 8) ^ p[i]) & 0xFF]);
    return c;
}

struct FlacInfo {
    uint32_t maxFrame = 0, rate = 0;
    int channels = 0, bps = 0;
    bool valid = false;
};

// Finds STREAMINFO in "fLaC"+blocks (MKV, native), dfLa (MP4) or an Ogg FLAC header packet.
FlacInfo parseStreamInfo(const std::vector<uint8_t>& d) {
    FlacInfo fi;
    size_t pos = SIZE_MAX;
    for (size_t i = 0; i + 4 <= d.size() && i < 64; ++i)
        if (std::memcmp(&d[i], "fLaC", 4) == 0) {
            pos = i + 4;
            break;
        }
    if (pos == SIZE_MAX) pos = (d.size() >= 4 + 38 && (d[4] & 0x7F) == 0) ? 4 : 0;  // dfLa: 4-byte full-box header
    if (pos + 4 + 18 > d.size() || (d[pos] & 0x7F) != 0) return fi;
    const uint8_t* s = &d[pos + 4];
    fi.maxFrame = rd24be(s + 7);
    fi.rate = (uint32_t(s[10]) << 12) | (uint32_t(s[11]) << 4) | (s[12] >> 4);
    fi.channels = ((s[12] >> 1) & 7) + 1;
    fi.bps = (((s[12] & 1) << 4) | (s[13] >> 4)) + 1;
    fi.valid = fi.rate > 0;
    return fi;
}

struct FrameHeader {
    int blockSize, channels, chanCode, bps;
    uint32_t rate;
    size_t length;  // header bytes including CRC-8
};

class FlacDecoder : public Decoder {
public:
    explicit FlacDecoder(const StreamInfo& s) {
        info_ = parseStreamInfo(s.codecPrivate);
        if (!info_.valid) {
            info_.rate = s.sampleRate;
            info_.channels = s.channels;
            info_.bps = s.bitsPerSample;
        }
        want_ = info_.maxFrame ? info_.maxFrame + 64 : 256 * 1024;
    }

    void decode(const Packet& pkt, AudioBuffer& out) override {
        out.samples.clear();
        buf_.insert(buf_.end(), pkt.data.begin(), pkt.data.end());
        run(out, false);
    }

    void flush(AudioBuffer& out) override {
        out.samples.clear();
        run(out, true);
    }

private:
    void run(AudioBuffer& out, bool atEnd) {
        size_t pos = 0;
        while (pos + 6 <= buf_.size()) {
            size_t avail = buf_.size() - pos;
            if (!atEnd && avail < want_) break;
            FrameHeader h;
            if (!parseHeader(&buf_[pos], avail, h)) {
                ++pos;
                continue;
            }
            size_t used = 0;
            bool ok = false;
            try {
                ok = decodeFrame(&buf_[pos], avail, h, used, out);
            } catch (const Error&) {
                ok = false;
            }
            if (!ok) {
                if (!atEnd && avail < want_ * 2 && avail < 4 * 1024 * 1024) break;  // maybe incomplete: wait
                ++pos;  // false sync or damaged frame
                continue;
            }
            pos += used;
        }
        if (atEnd) pos = buf_.size();
        buf_.erase(buf_.begin(), buf_.begin() + long(pos));
    }

    bool parseHeader(const uint8_t* p, size_t n, FrameHeader& h) {
        if (p[0] != 0xFF || (p[1] & 0xFE) != 0xF8) return false;
        int bsCode = p[2] >> 4, srCode = p[2] & 15, chCode = p[3] >> 4, ssCode = (p[3] >> 1) & 7;
        if ((p[3] & 1) || bsCode == 0 || srCode == 15 || chCode > 10 || ssCode == 3) return false;
        size_t i = 4;
        // UTF-8-style coded frame/sample number
        int extra = 0;
        uint8_t first = p[i];
        if (first < 0x80) extra = 0;
        else if ((first & 0xE0) == 0xC0) extra = 1;
        else if ((first & 0xF0) == 0xE0) extra = 2;
        else if ((first & 0xF8) == 0xF0) extra = 3;
        else if ((first & 0xFC) == 0xF8) extra = 4;
        else if ((first & 0xFE) == 0xFC) extra = 5;
        else if (first == 0xFE) extra = 6;
        else return false;
        if (i + 1 + size_t(extra) + 4 > n) return false;
        for (int k = 1; k <= extra; ++k)
            if ((p[i + size_t(k)] & 0xC0) != 0x80) return false;
        i += 1 + size_t(extra);

        if (bsCode == 1) h.blockSize = 192;
        else if (bsCode <= 5) h.blockSize = 576 << (bsCode - 2);
        else if (bsCode == 6) h.blockSize = p[i++] + 1;
        else if (bsCode == 7) {
            h.blockSize = ((p[i] << 8) | p[i + 1]) + 1;
            i += 2;
        } else h.blockSize = 256 << (bsCode - 8);

        static const uint32_t kRates[12] = {0, 88200, 176400, 192000, 8000, 16000, 22050, 24000, 32000, 44100, 48000, 96000};
        if (srCode == 0) h.rate = info_.rate;
        else if (srCode < 12) h.rate = kRates[srCode];
        else if (srCode == 12) h.rate = uint32_t(p[i++]) * 1000;
        else {
            h.rate = uint32_t((p[i] << 8) | p[i + 1]) * (srCode == 14 ? 10 : 1);
            i += 2;
        }
        static const int kBps[8] = {0, 8, 12, 0, 16, 20, 24, 32};
        h.bps = ssCode == 0 ? info_.bps : kBps[ssCode];
        h.chanCode = chCode;
        h.channels = chCode < 8 ? chCode + 1 : 2;
        if (i >= n || crc8(p, i) != p[i]) return false;
        h.length = i + 1;
        return h.rate > 0 && h.bps >= 4 && h.bps <= 32;
    }

    static int64_t readSignedWide(BitReader& br, int bits) {
        if (bits <= 32) return br.readSigned(bits);
        int64_t hi = br.readSigned(bits - 32);
        return int64_t(uint64_t(hi) << 32) | br.read(32);
    }

    static uint32_t readUnary(BitReader& br) {
        uint32_t q = 0;
        for (;;) {
            uint32_t v = br.peek(32);
            if (v) {
                int lz = 0;
                while (!(v & 0x80000000u)) {
                    v <<= 1;
                    ++lz;
                }
                br.skip(size_t(lz) + 1);
                return q + uint32_t(lz);
            }
            br.skip(32);
            q += 32;
            if (q > (1u << 24)) throw Error("FLAC residual is corrupt");
        }
    }

    void readResidual(BitReader& br, int64_t* res, int blockSize, int order) {
        int method = int(br.read(2));
        if (method > 1) throw Error("reserved FLAC residual coding");
        int paramBits = method == 0 ? 4 : 5;
        uint32_t escape = method == 0 ? 15 : 31;
        int partOrder = int(br.read(4));
        int parts = 1 << partOrder;
        int perPart = blockSize >> partOrder;
        if (perPart < order || (blockSize & (parts - 1))) throw Error("invalid FLAC partition order");
        int idx = order;
        for (int p = 0; p < parts; ++p) {
            int n = perPart - (p == 0 ? order : 0);
            uint32_t param = br.read(paramBits);
            if (param == escape) {
                int bits = int(br.read(5));
                for (int i = 0; i < n; ++i) res[idx++] = bits ? br.readSigned(bits) : 0;
            } else {
                for (int i = 0; i < n; ++i) {
                    uint64_t u = (uint64_t(readUnary(br)) << param) | (param ? br.read(int(param)) : 0);
                    res[idx++] = int64_t(u >> 1) ^ -int64_t(u & 1);
                }
            }
        }
    }

    void decodeSubframe(BitReader& br, int64_t* out, int blockSize, int bps) {
        if (br.readBit()) throw Error("FLAC subframe padding bit set");
        int type = int(br.read(6));
        int wasted = 0;
        if (br.readBit()) {
            wasted = 1;
            while (!br.readBit()) ++wasted;
        }
        bps -= wasted;
        if (bps <= 0) throw Error("invalid FLAC wasted bits");

        if (type == 0) {
            int64_t v = readSignedWide(br, bps);
            std::fill(out, out + blockSize, v);
        } else if (type == 1) {
            for (int i = 0; i < blockSize; ++i) out[i] = readSignedWide(br, bps);
        } else if (type >= 8 && type <= 12) {
            int order = type - 8;
            if (order > blockSize) throw Error("FLAC predictor order exceeds block size");
            for (int i = 0; i < order; ++i) out[i] = readSignedWide(br, bps);
            readResidual(br, out, blockSize, order);
            for (int i = order; i < blockSize; ++i) {
                int64_t r = out[i];
                switch (order) {
                    case 0: break;
                    case 1: r += out[i - 1]; break;
                    case 2: r += 2 * out[i - 1] - out[i - 2]; break;
                    case 3: r += 3 * out[i - 1] - 3 * out[i - 2] + out[i - 3]; break;
                    case 4: r += 4 * out[i - 1] - 6 * out[i - 2] + 4 * out[i - 3] - out[i - 4]; break;
                }
                out[i] = r;
            }
        } else if (type >= 32) {
            int order = (type & 31) + 1;
            if (order > blockSize) throw Error("FLAC predictor order exceeds block size");
            for (int i = 0; i < order; ++i) out[i] = readSignedWide(br, bps);
            int precision = int(br.read(4)) + 1;
            if (precision == 16) throw Error("invalid FLAC LPC precision");
            int shift = br.readSigned(5);
            if (shift < 0) throw Error("negative FLAC LPC shift");
            int64_t coef[32];
            for (int i = 0; i < order; ++i) coef[i] = br.readSigned(precision);
            readResidual(br, out, blockSize, order);
            for (int i = order; i < blockSize; ++i) {
                int64_t sum = 0;
                for (int j = 0; j < order; ++j) sum += coef[j] * out[i - 1 - j];
                out[i] += sum >> shift;
            }
        } else {
            throw Error("reserved FLAC subframe type");
        }
        if (wasted)
            for (int i = 0; i < blockSize; ++i) out[i] = int64_t(uint64_t(out[i]) << wasted);
    }

    bool decodeFrame(const uint8_t* p, size_t n, const FrameHeader& h, size_t& used, AudioBuffer& out) {
        BitReader br(p, n);
        br.skip(h.length * 8);
        const int bs = h.blockSize;
        ch_.resize(size_t(h.channels));
        for (int c = 0; c < h.channels; ++c) {
            ch_[size_t(c)].resize(size_t(bs));
            int extra = (h.chanCode == 8 && c == 1) || (h.chanCode == 9 && c == 0) || (h.chanCode == 10 && c == 1);
            decodeSubframe(br, ch_[size_t(c)].data(), bs, h.bps + extra);
        }
        br.alignToByte();
        size_t end = br.position() / 8;
        if (end + 2 > n) return false;
        if (crc16(p, end) != rd16be(p + end)) return false;
        used = end + 2;

        if (h.chanCode >= 8) {
            int64_t* a = ch_[0].data();
            int64_t* b = ch_[1].data();
            for (int i = 0; i < bs; ++i) {
                if (h.chanCode == 8) b[i] = a[i] - b[i];        // left/side
                else if (h.chanCode == 9) a[i] = a[i] + b[i];   // side/right
                else {                                          // mid/side
                    int64_t mid = (a[i] << 1) | (b[i] & 1), side = b[i];
                    a[i] = (mid + side) >> 1;
                    b[i] = (mid - side) >> 1;
                }
            }
        }

        if (channels_ == 0) {
            channels_ = h.channels;
            rate_ = h.rate;
        }
        if (h.channels != channels_) throw Error("FLAC channel count changed mid-stream");
        if (h.rate != rate_) warnOnce("the FLAC stream changes sample rate partway through");
        out.sampleRate = rate_;
        out.channels = uint16_t(channels_);
        out.channelMask = defaultChannelMask(channels_);
        const float scale = 1.0f / float(int64_t(1) << (h.bps - 1));
        size_t base = out.samples.size();
        out.samples.resize(base + size_t(bs) * size_t(channels_));
        float* o = out.samples.data() + base;
        for (int i = 0; i < bs; ++i)
            for (int c = 0; c < channels_; ++c) o[i * channels_ + c] = float(ch_[size_t(c)][size_t(i)]) * scale;
        return true;
    }

    FlacInfo info_;
    size_t want_;
    std::vector<uint8_t> buf_;
    std::vector<std::vector<int64_t>> ch_;
    int channels_ = 0;
    uint32_t rate_ = 0;
};

}  // namespace

std::unique_ptr<Decoder> createFlacDecoder(const StreamInfo& stream) { return std::make_unique<FlacDecoder>(stream); }

}  // namespace ac
