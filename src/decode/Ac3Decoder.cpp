// AC-3 (Dolby Digital) decoder, written from ATSC A/52 (1995), sections 5 and 7.
//
// Handles all channel modes (1/0 .. 3/2, dual mono) with LFE, coupling, rematrixing,
// block switching, delta bit allocation, dither and dynamic range control (applied in
// "line mode", as common decoders do by default). Output uses WAV channel order.
// E-AC-3 (bsid 11-16) is detected and reported as unsupported.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

#include "core/BitReader.h"
#include "decode/Decoder.h"
#include "dsp/Mdct.h"

namespace ac {

namespace {

constexpr double kPi = 3.14159265358979323846;

// ---- A/52 tables (section 7.2.3) ----
const int kSlowDec[4] = {0x0f, 0x11, 0x13, 0x15};
const int kFastDec[4] = {0x3f, 0x53, 0x67, 0x7b};
const int kSlowGain[4] = {0x540, 0x4d8, 0x478, 0x410};
const int kDbPerBit[4] = {0x000, 0x700, 0x900, 0xb00};
const int kFloor[8] = {0x2f0, 0x2b0, 0x270, 0x230, 0x1f0, 0x170, 0x0f0, -2048 /* 0xf800 */};
const int kFastGain[8] = {0x080, 0x100, 0x180, 0x200, 0x280, 0x300, 0x380, 0x400};

// Table 7.12: first bin of each of the 50 bands (plus the end, 253).
const int kBandStart[51] = {0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10,  11,  12,  13,  14,  15,  16,
                            17, 18, 19, 20, 21, 22, 23, 24, 25, 26,  27,  28,  31,  34,  37,  40,  43,
                            46, 49, 55, 61, 67, 73, 79, 85, 97, 109, 121, 133, 157, 181, 205, 229, 253};

// Table 7.14: log-addition table.
const int kLogAdd[256] = {
    0x40, 0x3f, 0x3e, 0x3d, 0x3c, 0x3b, 0x3a, 0x39, 0x38, 0x37, 0x36, 0x35, 0x34, 0x34, 0x33, 0x32,
    0x31, 0x30, 0x2f, 0x2f, 0x2e, 0x2d, 0x2c, 0x2c, 0x2b, 0x2a, 0x29, 0x29, 0x28, 0x27, 0x26, 0x26,
    0x25, 0x24, 0x24, 0x23, 0x23, 0x22, 0x21, 0x21, 0x20, 0x20, 0x1f, 0x1e, 0x1e, 0x1d, 0x1d, 0x1c,
    0x1c, 0x1b, 0x1b, 0x1a, 0x1a, 0x19, 0x19, 0x18, 0x18, 0x17, 0x17, 0x16, 0x16, 0x15, 0x15, 0x15,
    0x14, 0x14, 0x13, 0x13, 0x13, 0x12, 0x12, 0x12, 0x11, 0x11, 0x11, 0x10, 0x10, 0x10, 0x0f, 0x0f,
    0x0f, 0x0e, 0x0e, 0x0e, 0x0d, 0x0d, 0x0d, 0x0d, 0x0c, 0x0c, 0x0c, 0x0c, 0x0b, 0x0b, 0x0b, 0x0b,
    0x0a, 0x0a, 0x0a, 0x0a, 0x0a, 0x09, 0x09, 0x09, 0x09, 0x09, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08,
    0x07, 0x07, 0x07, 0x07, 0x07, 0x07, 0x06, 0x06, 0x06, 0x06, 0x06, 0x06, 0x06, 0x06, 0x05, 0x05,
    0x05, 0x05, 0x05, 0x05, 0x05, 0x05, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04,
    0x04, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x02,
    0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x02,
    0x02, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

// Table 7.15: hearing threshold, [fscod][band] (fscod 0 = 48 kHz, 1 = 44.1 kHz, 2 = 32 kHz).
const int kHearingThreshold[3][50] = {
    {0x04d0, 0x04d0, 0x0440, 0x0400, 0x03e0, 0x03c0, 0x03b0, 0x03b0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x0390, 0x0390, 0x0390, 0x0380, 0x0380, 0x0370, 0x0370, 0x0360, 0x0360, 0x0350, 0x0350, 0x0340, 0x0340, 0x0330, 0x0320, 0x0310, 0x0300, 0x02f0, 0x02f0, 0x02f0, 0x02f0, 0x0300, 0x0310, 0x0340, 0x0390, 0x03e0, 0x0420, 0x0460, 0x0490, 0x04a0, 0x0460, 0x0440, 0x0440, 0x0520, 0x0800, 0x0840, 0x0840},
    {0x04f0, 0x04f0, 0x0460, 0x0410, 0x03e0, 0x03d0, 0x03c0, 0x03b0, 0x03b0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x0390, 0x0390, 0x0390, 0x0380, 0x0380, 0x0380, 0x0370, 0x0370, 0x0360, 0x0360, 0x0350, 0x0350, 0x0340, 0x0340, 0x0320, 0x0310, 0x0300, 0x02f0, 0x02f0, 0x02f0, 0x02f0, 0x0300, 0x0320, 0x0350, 0x0390, 0x03e0, 0x0420, 0x0450, 0x04a0, 0x0490, 0x0460, 0x0440, 0x0480, 0x0630, 0x0840, 0x0840},
    {0x0580, 0x0580, 0x04b0, 0x0450, 0x0420, 0x03f0, 0x03e0, 0x03d0, 0x03c0, 0x03b0, 0x03b0, 0x03b0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x03a0, 0x0390, 0x0390, 0x0390, 0x0390, 0x0380, 0x0380, 0x0380, 0x0370, 0x0360, 0x0350, 0x0340, 0x0330, 0x0320, 0x0310, 0x0300, 0x02f0, 0x02f0, 0x02f0, 0x0300, 0x0310, 0x0330, 0x0350, 0x03c0, 0x0410, 0x0470, 0x04a0, 0x0460, 0x0440, 0x0450, 0x04e0}};

// Table 7.16: bit allocation pointer table.
const int kBapTab[64] = {0,  1,  1,  1,  1,  1,  2,  2,  3,  3,  3,  4,  4,  5,  5,  6,  6,  6,  6,  7,  7,  7,
                         7,  8,  8,  8,  8,  9,  9,  9,  9,  10, 10, 10, 10, 11, 11, 11, 11, 12, 12, 12, 12, 13,
                         13, 13, 13, 14, 14, 14, 14, 14, 14, 14, 14, 15, 15, 15, 15, 15, 15, 15, 15, 15};

// Table 7.18: mantissa bits for asymmetric quantisation (bap 6..15).
const int kAsymBits[16] = {0, 0, 0, 0, 0, 0, 5, 6, 7, 8, 9, 10, 11, 12, 14, 16};

const int kRematBands[5] = {13, 25, 37, 61, 253};

struct Tables {
    int bandOf[256];  // masktab
    float window[256];
    float sym1[3], sym2[5], sym3[7], sym4[11], sym5[15];
    std::vector<std::complex<float>> tw512, tw256;  // pre/post twiddles (xcos1 + j xsin1, xcos2 + j xsin2)
    Fft fft128{128}, fft64{64};

    Tables() {
        for (int b = 0; b < 50; ++b)
            for (int k = kBandStart[b]; k < kBandStart[b + 1]; ++k) bandOf[k] = b;
        for (int k = 253; k < 256; ++k) bandOf[k] = 49;
        // Kaiser-Bessel-derived window, alpha = 5, N = 512 (Table 7.33 lists these values).
        auto i0 = [](double x) {
            double s = 1, t = 1;
            for (int k = 1; k < 50; ++k) {
                t *= (x / 2) / k;
                s += t * t;
            }
            return s;
        };
        double kw[257], total = 0;
        for (int i = 0; i <= 256; ++i) {
            double r = (i - 128.0) / 128.0;
            kw[i] = i0(kPi * 5.0 * std::sqrt(std::max(0.0, 1 - r * r)));
            total += kw[i];
        }
        double acc = 0;
        for (int i = 0; i < 256; ++i) {
            acc += kw[i];
            window[i] = float(std::sqrt(acc / total));
        }
        for (int c = 0; c < 3; ++c) sym1[c] = float((c - 1) * 2.0 / 3);
        for (int c = 0; c < 5; ++c) sym2[c] = float((c - 2) * 2.0 / 5);
        for (int c = 0; c < 7; ++c) sym3[c] = float((c - 3) * 2.0 / 7);
        for (int c = 0; c < 11; ++c) sym4[c] = float((c - 5) * 2.0 / 11);
        for (int c = 0; c < 15; ++c) sym5[c] = float((c - 7) * 2.0 / 15);
        const int N = 512;
        for (int k = 0; k < N / 4; ++k) {
            double a = 2 * kPi * (8 * k + 1) / (8.0 * N);
            tw512.emplace_back(float(-std::cos(a)), float(-std::sin(a)));
        }
        for (int k = 0; k < N / 8; ++k) {
            double a = 2 * kPi * (8 * k + 1) / (4.0 * N);
            tw256.emplace_back(float(-std::cos(a)), float(-std::sin(a)));
        }
    }
};

const Tables& tables() {
    static const Tables t;
    return t;
}

// ---- parametric bit allocation (section 7.2.2) ----
struct BitAllocParams {
    int sdecay, fdecay, sgain, dbknee, floor, fscod;
};

int calcLowcomp(int a, int b0, int b1, int bin) {
    if (bin < 7) {
        if (b0 + 256 == b1) a = 384;
        else if (b0 > b1) a = std::max(0, a - 64);
    } else if (bin < 20) {
        if (b0 + 256 == b1) a = 320;
        else if (b0 > b1) a = std::max(0, a - 64);
    } else {
        a = std::max(0, a - 128);
    }
    return a;
}

struct Delta {
    int mode = 2;  // 0 reuse / 1 new / 2 none
    int nseg = 0, offset[8] = {}, len[8] = {}, ba[8] = {};
};

void computeBap(const BitAllocParams& p, const uint8_t* exp, int start, int end, int fgain, int snroffset,
                int fastleak, int slowleak, bool isLfe, const Delta& d, uint8_t* bap) {
    const Tables& t = tables();
    if (end <= start) return;
    int psd[256], bndpsd[50] = {}, excite[50] = {}, mask[50] = {};
    for (int bin = start; bin < end; ++bin) psd[bin] = 3072 - (exp[bin] << 7);

    // PSD integration (log-addition within each band)
    int bin = start, band = t.bandOf[start];
    do {
        int v = psd[bin++];
        int bandEnd = std::min(kBandStart[band + 1], end);
        for (; bin < bandEnd; ++bin) {
            int c = v - psd[bin];
            int adr = std::min(std::abs(c) >> 1, 255);
            v = (c >= 0 ? v : psd[bin]) + kLogAdd[adr];
        }
        bndpsd[band++] = v;
    } while (end > kBandStart[band]);

    // excitation
    const int bndstrt = t.bandOf[start], bndend = t.bandOf[end - 1] + 1;
    int begin;
    if (bndstrt == 0) {
        int lowcomp = 0;
        lowcomp = calcLowcomp(lowcomp, bndpsd[0], bndpsd[1], 0);
        excite[0] = bndpsd[0] - fgain - lowcomp;
        lowcomp = calcLowcomp(lowcomp, bndpsd[1], bndpsd[2], 1);
        excite[1] = bndpsd[1] - fgain - lowcomp;
        begin = 7;
        for (int b = 2; b < 7; ++b) {
            if (!(isLfe && b == 6)) lowcomp = calcLowcomp(lowcomp, bndpsd[b], bndpsd[b + 1], b);
            fastleak = bndpsd[b] - fgain;
            slowleak = bndpsd[b] - p.sgain;
            excite[b] = fastleak - lowcomp;
            if (!(isLfe && b == 6) && bndpsd[b] <= bndpsd[b + 1]) {
                begin = b + 1;
                break;
            }
        }
        for (int b = begin; b < std::min(bndend, 22); ++b) {
            if (!(isLfe && b == 6)) lowcomp = calcLowcomp(lowcomp, bndpsd[b], bndpsd[b + 1], b);
            fastleak = std::max(fastleak - p.fdecay, bndpsd[b] - fgain);
            slowleak = std::max(slowleak - p.sdecay, bndpsd[b] - p.sgain);
            excite[b] = std::max(fastleak - lowcomp, slowleak);
        }
        begin = 22;
    } else {
        begin = bndstrt;
    }
    for (int b = begin; b < bndend; ++b) {
        fastleak = std::max(fastleak - p.fdecay, bndpsd[b] - fgain);
        slowleak = std::max(slowleak - p.sdecay, bndpsd[b] - p.sgain);
        excite[b] = std::max(fastleak, slowleak);
    }

    // masking curve
    for (int b = bndstrt; b < bndend; ++b) {
        if (bndpsd[b] < p.dbknee) excite[b] += (p.dbknee - bndpsd[b]) >> 2;
        mask[b] = std::max(excite[b], kHearingThreshold[p.fscod][b]);
    }

    // delta bit allocation
    if (d.mode == 0 || d.mode == 1) {
        int b = 0;
        for (int seg = 0; seg <= d.nseg; ++seg) {
            b += d.offset[seg];
            int delta = d.ba[seg] >= 4 ? (d.ba[seg] - 3) << 7 : (d.ba[seg] - 4) << 7;
            for (int k = 0; k < d.len[seg] && b < 50; ++k) mask[b++] += delta;
        }
    }

    // bit allocation pointers
    bin = start;
    band = t.bandOf[start];
    do {
        int m = mask[band] - snroffset - p.floor;
        if (m < 0) m = 0;
        m &= 0x1fe0;
        m += p.floor;
        int bandEnd = std::min(kBandStart[band + 1], end);
        for (; bin < bandEnd; ++bin) {
            int address = std::clamp((psd[bin] - m) >> 5, 0, 63);
            bap[bin] = uint8_t(kBapTab[address]);
        }
        ++band;
    } while (end > kBandStart[band]);
}

// ---- frame parsing ----
struct FrameInfo {
    int fscod = 0, frmsizecod = 0, bsid = 0, acmod = 0, lfeon = 0;
    int frameBytes = 0;
    uint32_t sampleRate = 0;
    int nfchans = 0;
};

const int kChannelsForAcmod[8] = {2, 1, 2, 3, 3, 4, 4, 5};

bool parseSyncInfo(const uint8_t* p, size_t n, FrameInfo& f) {
    if (n < 8 || p[0] != 0x0B || p[1] != 0x77) return false;
    f.fscod = p[4] >> 6;
    f.frmsizecod = p[4] & 0x3F;
    f.bsid = p[5] >> 3;
    f.acmod = p[6] >> 5;
    if (f.fscod == 3 || f.frmsizecod > 37) return f.bsid > 10;  // E-AC-3 uses a different header
    static const int kRates[19] = {32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384, 448, 512, 576, 640};
    int kbps = kRates[f.frmsizecod >> 1];
    int words = f.fscod == 0 ? kbps * 2 : f.fscod == 2 ? kbps * 3 : kbps * 320 / 147 + (f.frmsizecod & 1);
    f.frameBytes = words * 2;
    static const uint32_t kSampleRates[3] = {48000, 44100, 32000};
    f.sampleRate = kSampleRates[f.fscod];
    f.nfchans = kChannelsForAcmod[f.acmod];
    // lfeon follows acmod and its optional 2-bit fields (cmixlev, surmixlev, dsurmod)
    BitReader br(p + 6, n - 6);
    br.skip(3);
    if ((f.acmod & 1) && f.acmod != 1) br.skip(2);
    if (f.acmod & 4) br.skip(2);
    if (f.acmod == 2) br.skip(2);
    f.lfeon = int(br.read(1));
    return true;
}

class Ac3Decoder : public Decoder {
public:
    explicit Ac3Decoder(const StreamInfo&) {}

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
        while (buf_.size() - pos >= 8) {
            FrameInfo f;
            if (!parseSyncInfo(&buf_[pos], buf_.size() - pos, f)) {
                ++pos;
                continue;
            }
            if (f.bsid > 10)
                throw UnsupportedError("this is E-AC-3 (Dolby Digital Plus) audio, which is not supported (only AC-3)");
            if (f.bsid > 8) {
                ++pos;
                continue;
            }
            size_t end = pos + size_t(f.frameBytes);
            if (end > buf_.size()) {
                if (atEnd) pos = buf_.size();
                break;
            }
            // Next frame should follow immediately (guards against false sync words).
            if (end + 2 <= buf_.size() && !(buf_[end] == 0x0B && buf_[end + 1] == 0x77)) {
                ++pos;
                continue;
            }
            if (end + 2 > buf_.size() && !atEnd && end != buf_.size()) break;
            decodeFrameGuarded(&buf_[pos], f, out);
            pos = end;
        }
        buf_.erase(buf_.begin(), buf_.begin() + long(pos));
    }

    void decodeFrameGuarded(const uint8_t* p, const FrameInfo& f, AudioBuffer& out) {
        const int outCh = f.nfchans + f.lfeon;
        if (channels_ == 0) {
            channels_ = outCh;
            rate_ = f.sampleRate;
            acmod_ = f.acmod;
            lfe_ = f.lfeon;
            setupLayout();
        }
        size_t base = out.samples.size();
        try {
            if (outCh != channels_) throw Error("AC-3 channel layout changed mid-stream");
            decodeFrame(p, f, out);
            ++decoded_;
            errors_ = 0;
        } catch (const UnsupportedError&) {
            throw;
        } catch (const Error& e) {
            out.samples.resize(base);
            if (decoded_ == 0 && ++errors_ >= 8) throw Error(std::string("could not decode the AC-3 audio (") + e.what() + ")");
            out.samples.resize(base + 1536 * size_t(channels_), 0.0f);
            if (!firstError_.size()) firstError_ = e.what();
            warnOnce("some damaged AC-3 frames were replaced with silence (" + firstError_ + ")");
        }
        out.sampleRate = rate_;
        out.channels = uint16_t(channels_);
        out.channelMask = mask_;
        if (f.sampleRate != rate_) warnOnce("the AC-3 stream changes sample rate partway through");
    }

    // Output order: WAV order built from AC-3 order (L C R / Ls Rs / LFE last in the stream).
    void setupLayout() {
        // AC-3 channel order per acmod (fbw channels), then LFE.
        // Map to WAV: FL FR FC LFE (BL BR | BC)
        std::vector<int> m;  // m[wavIndex] = ac3 channel index
        const int lfeIdx = kChannelsForAcmod[acmod_];
        switch (acmod_) {
            case 0: m = {0, 1}; mask_ = kSpkFL | kSpkFR; break;  // dual mono, played as two channels
            case 1: m = {0}; mask_ = kSpkFC; break;
            case 2: m = {0, 1}; mask_ = kSpkFL | kSpkFR; break;
            case 3: m = {0, 2, 1}; mask_ = kSpkFL | kSpkFR | kSpkFC; break;
            case 4: m = {0, 1, 2}; mask_ = kSpkFL | kSpkFR | kSpkBC; break;
            case 5: m = {0, 2, 1, 3}; mask_ = kSpkFL | kSpkFR | kSpkFC | kSpkBC; break;
            case 6: m = {0, 1, 2, 3}; mask_ = kSpkFL | kSpkFR | kSpkBL | kSpkBR; break;
            default: m = {0, 2, 1, 3, 4}; mask_ = kSpkFL | kSpkFR | kSpkFC | kSpkBL | kSpkBR; break;
        }
        if (lfe_) {
            // LFE goes after FL FR FC (or after FL FR when there is no centre)
            size_t at = (mask_ & kSpkFC) ? 3 : 2;
            if (acmod_ == 1) at = 1;
            m.insert(m.begin() + long(at), lfeIdx);
            mask_ |= kSpkLFE;
        }
        map_ = m;
    }

    void decodeFrame(const uint8_t* p, const FrameInfo& f, AudioBuffer& out) {
        BitReader br(p, size_t(f.frameBytes));
        br.skip(16 + 16 + 2 + 6);  // syncinfo
        // ---- bsi ----
        br.skip(5 + 3);  // bsid, bsmod
        const int acmod = int(br.read(3));
        if ((acmod & 1) && acmod != 1) br.skip(2);  // cmixlev
        if (acmod & 4) br.skip(2);                 // surmixlev
        if (acmod == 2) br.skip(2);                // dsurmod
        const bool lfeon = br.readBit();
        br.skip(5);  // dialnorm
        if (br.readBit()) br.skip(8);
        if (br.readBit()) br.skip(8);
        if (br.readBit()) br.skip(7);
        if (acmod == 0) {
            br.skip(5);
            if (br.readBit()) br.skip(8);
            if (br.readBit()) br.skip(8);
            if (br.readBit()) br.skip(7);
        }
        br.skip(2);                     // copyrightb, origbs
        if (br.readBit()) br.skip(14);  // timecod1 / xbsi1
        if (br.readBit()) br.skip(14);  // timecod2 / xbsi2
        if (br.readBit()) br.skip((br.read(6) + 1) * 8);

        const int nfch = kChannelsForAcmod[acmod];
        BitAllocParams bap{0, 0, 0, 0, 0, f.fscod};
        resetFrameState();

        const size_t base = out.samples.size();
        out.samples.resize(base + 1536 * size_t(channels_), 0.0f);
        for (int blk = 0; blk < 6; ++blk) {
            decodeBlock(br, blk, acmod, nfch, lfeon, bap);
            // interleave the 256 new samples of each channel into the output
            float* o = out.samples.data() + base + size_t(blk) * 256 * size_t(channels_);
            for (int w = 0; w < channels_; ++w) {
                const float* src = pcm_[map_[size_t(w)]];
                for (int i = 0; i < 256; ++i) o[size_t(i) * size_t(channels_) + size_t(w)] = src[i];
            }
        }
    }

    void resetFrameState() {
        for (auto& d : delta_) d = Delta();
        cplDelta_ = Delta();
        for (auto& e : endmant_) e = 0;
        dynrng_[0] = dynrng_[1] = 1.0f;
    }

    // ---- per-block state ----
    static constexpr int kCpl = 5;   // index of the coupling channel in exponent/bap arrays
    static constexpr int kLfe = 6;   // index of the LFE channel
    uint8_t exp_[7][256] = {};
    uint8_t bap_[7][256] = {};
    float coef_[7][256] = {};
    int endmant_[5] = {};
    bool chincpl_[5] = {}, blksw_[5] = {}, dithflag_[5] = {};
    bool cplinu_ = false, phsflginu_ = false;
    int cplbegf_ = 0, cplendf_ = 0, ncplbnd_ = 0, cplstrt_ = 0, cplend_ = 0;
    int cplBandOfSub_[18] = {};
    float cplco_[5][18] = {};
    bool phsflg_[18] = {};
    bool rematflg_[4] = {};
    int sdcycod_ = 0, fdcycod_ = 0, sgaincod_ = 0, dbpbcod_ = 0, floorcod_ = 0;
    int csnroffst_ = 0, fsnroffst_[7] = {}, fgaincod_[7] = {};
    int cplfleak_ = 0, cplsleak_ = 0;
    Delta delta_[5], cplDelta_;
    float dynrng_[2] = {1, 1};
    float delay_[6][256] = {};
    float pcm_[6][256] = {};
    uint32_t rng_ = 0x2B1AC3u;

    float dither() {
        rng_ = rng_ * 1664525u + 1013904223u;
        return float(int32_t(rng_)) / 2147483648.0f * 0.707f;
    }

    static float dynGain(int v) {
        // X (3 msb, signed): 6.02 dB steps * (X + 1); Y (5 lsb): 0.1Y3..Y7 fraction
        int x = (v >> 5) & 7;
        if (x & 4) x -= 8;
        float y = float(32 + (v & 31)) / 64.0f;
        return std::ldexp(y, x + 1);
    }

    void decodeExponents(BitReader& br, int strategy, int absexp, int ngrps, uint8_t* exp, int firstBin) {
        const int grpsize = strategy == 1 ? 1 : strategy == 2 ? 2 : 4;
        int prev = absexp;
        int bin = firstBin;
        for (int g = 0; g < ngrps; ++g) {
            int gexp = int(br.read(7));
            if (gexp >= 125) throw Error("invalid AC-3 exponent group");
            int d[3] = {gexp / 25 - 2, (gexp % 25) / 5 - 2, (gexp % 25) % 5 - 2};
            for (int k = 0; k < 3; ++k) {
                prev += d[k];
                if (prev < 0 || prev > 24) throw Error("AC-3 exponent out of range");
                for (int j = 0; j < grpsize; ++j)
                    if (bin < 256) exp[bin++] = uint8_t(prev);
            }
        }
    }

    // Reads the mantissas for bins [start, end) of channel slot `ch` into coef_[ch].
    struct Groups {
        int n1 = 0, n2 = 0, n4 = 0;  // remaining buffered values
        float v1[3], v2[3], v4[2];
    };

    void readMantissas(BitReader& br, int ch, int start, int end, Groups& g, bool dither) {
        const Tables& t = tables();
        for (int bin = start; bin < end; ++bin) {
            int b = bap_[ch][bin];
            float m;
            switch (b) {
                case 0: m = dither ? this->dither() : 0.0f; break;
                case 1:
                    if (g.n1 == 0) {
                        int code = int(br.read(5));
                        if (code >= 27) throw Error("invalid AC-3 mantissa group");
                        g.v1[0] = t.sym1[code / 9];
                        g.v1[1] = t.sym1[(code % 9) / 3];
                        g.v1[2] = t.sym1[code % 3];
                        g.n1 = 3;
                    }
                    m = g.v1[3 - g.n1--];
                    break;
                case 2:
                    if (g.n2 == 0) {
                        int code = int(br.read(7));
                        if (code >= 125) throw Error("invalid AC-3 mantissa group");
                        g.v2[0] = t.sym2[code / 25];
                        g.v2[1] = t.sym2[(code % 25) / 5];
                        g.v2[2] = t.sym2[code % 5];
                        g.n2 = 3;
                    }
                    m = g.v2[3 - g.n2--];
                    break;
                case 3: {
                    int code = int(br.read(3));
                    if (code >= 7) throw Error("invalid AC-3 mantissa");
                    m = t.sym3[code];
                    break;
                }
                case 4:
                    if (g.n4 == 0) {
                        int code = int(br.read(7));
                        if (code >= 121) throw Error("invalid AC-3 mantissa group");
                        g.v4[0] = t.sym4[code / 11];
                        g.v4[1] = t.sym4[code % 11];
                        g.n4 = 2;
                    }
                    m = g.v4[2 - g.n4--];
                    break;
                case 5: {
                    int code = int(br.read(4));
                    if (code >= 15) throw Error("invalid AC-3 mantissa");
                    m = t.sym5[code];
                    break;
                }
                default: {
                    int bits = kAsymBits[b];
                    m = float(br.readSigned(bits)) / float(1 << (bits - 1));
                    break;
                }
            }
            coef_[ch][bin] = std::ldexp(m, -int(exp_[ch][bin]));
        }
    }

    void decodeBlock(BitReader& br, int blk, int acmod, int nfch, bool lfeon, BitAllocParams& ba) {
        for (int ch = 0; ch < nfch; ++ch) blksw_[ch] = br.readBit();
        for (int ch = 0; ch < nfch; ++ch) dithflag_[ch] = br.readBit();
        if (br.readBit()) dynrng_[0] = dynGain(int(br.read(8)));
        else if (blk == 0) dynrng_[0] = 1.0f;
        if (acmod == 0) {
            if (br.readBit()) dynrng_[1] = dynGain(int(br.read(8)));
            else if (blk == 0) dynrng_[1] = 1.0f;
        } else {
            dynrng_[1] = dynrng_[0];
        }

        // coupling strategy
        if (br.readBit()) {
            cplinu_ = br.readBit();
            if (cplinu_) {
                for (int ch = 0; ch < nfch; ++ch) chincpl_[ch] = br.readBit();
                phsflginu_ = acmod == 2 ? br.readBit() : false;
                cplbegf_ = int(br.read(4));
                cplendf_ = int(br.read(4));
                const int nsub = 3 + cplendf_ - cplbegf_;
                if (nsub < 1) throw Error("invalid AC-3 coupling range");
                ncplbnd_ = 1;
                cplBandOfSub_[0] = 0;
                for (int s = 1; s < nsub; ++s) {
                    if (!br.readBit()) ++ncplbnd_;
                    cplBandOfSub_[s] = ncplbnd_ - 1;
                }
                cplstrt_ = 37 + 12 * cplbegf_;
                cplend_ = 37 + 12 * (cplendf_ + 3);
            } else {
                for (int ch = 0; ch < nfch; ++ch) chincpl_[ch] = false;
            }
        } else if (blk == 0) {
            throw Error("AC-3 block 0 lacks coupling strategy");
        }

        // coupling coordinates
        if (cplinu_) {
            bool anyNew = false;
            for (int ch = 0; ch < nfch; ++ch) {
                if (!chincpl_[ch]) continue;
                if (br.readBit()) {
                    anyNew = true;
                    int mstr = int(br.read(2));
                    for (int b = 0; b < ncplbnd_; ++b) {
                        int e = int(br.read(4)), mant = int(br.read(4));
                        float v = e == 15 ? mant / 16.0f : (mant + 16) / 32.0f;
                        cplco_[ch][b] = std::ldexp(v, -(e + 3 * mstr)) * 8.0f;
                    }
                }
            }
            if (acmod == 2 && phsflginu_ && anyNew)
                for (int b = 0; b < ncplbnd_; ++b) phsflg_[b] = br.readBit();
        }

        // rematrixing
        if (acmod == 2 && br.readBit()) {
            int n = (!cplinu_ || cplbegf_ > 2) ? 4 : cplbegf_ > 0 ? 3 : 2;
            for (int r = 0; r < 4; ++r) rematflg_[r] = r < n ? br.readBit() : false;
        }

        // exponent strategies
        int cplexpstr = 0, chexpstr[5] = {}, lfeexpstr = 0;
        if (cplinu_) cplexpstr = int(br.read(2));
        for (int ch = 0; ch < nfch; ++ch) chexpstr[ch] = int(br.read(2));
        if (lfeon) lfeexpstr = int(br.read(1));
        for (int ch = 0; ch < nfch; ++ch) {
            if (chexpstr[ch] == 0) continue;
            if (chincpl_[ch]) {
                endmant_[ch] = cplstrt_;
            } else {
                int bw = int(br.read(6));
                if (bw > 60) throw Error("invalid AC-3 bandwidth code");
                endmant_[ch] = 37 + 3 * (bw + 12);
            }
        }
        if (blk == 0 && (std::any_of(chexpstr, chexpstr + nfch, [](int s) { return s == 0; }) || (cplinu_ && !cplexpstr)))
            throw Error("AC-3 block 0 reuses exponents");

        // exponents
        if (cplinu_ && cplexpstr) {
            int absexp = int(br.read(4)) << 1;
            int grp = cplexpstr == 1 ? 3 : cplexpstr == 2 ? 6 : 12;
            int ngrps = (cplend_ - cplstrt_) / grp;
            decodeExponents(br, cplexpstr, absexp, ngrps, exp_[kCpl], cplstrt_);
        }
        for (int ch = 0; ch < nfch; ++ch) {
            if (!chexpstr[ch]) continue;
            int s = chexpstr[ch];
            int ngrps = s == 1 ? (endmant_[ch] - 1) / 3 : s == 2 ? (endmant_[ch] - 1 + 3) / 6 : (endmant_[ch] - 1 + 9) / 12;
            int absexp = int(br.read(4));
            exp_[ch][0] = uint8_t(absexp);
            decodeExponents(br, s, absexp, ngrps, exp_[ch], 1);
            br.skip(2);  // gainrng
        }
        if (lfeon && lfeexpstr) {
            int absexp = int(br.read(4));
            exp_[kLfe][0] = uint8_t(absexp);
            decodeExponents(br, 1, absexp, 2, exp_[kLfe], 1);
        }

        // bit allocation parameters
        if (br.readBit()) {
            sdcycod_ = int(br.read(2));
            fdcycod_ = int(br.read(2));
            sgaincod_ = int(br.read(2));
            dbpbcod_ = int(br.read(2));
            floorcod_ = int(br.read(3));
        } else if (blk == 0) {
            throw Error("AC-3 block 0 lacks bit allocation parameters");
        }
        if (br.readBit()) {
            csnroffst_ = int(br.read(6));
            if (cplinu_) {
                fsnroffst_[kCpl] = int(br.read(4));
                fgaincod_[kCpl] = int(br.read(3));
            }
            for (int ch = 0; ch < nfch; ++ch) {
                fsnroffst_[ch] = int(br.read(4));
                fgaincod_[ch] = int(br.read(3));
            }
            if (lfeon) {
                fsnroffst_[kLfe] = int(br.read(4));
                fgaincod_[kLfe] = int(br.read(3));
            }
        } else if (blk == 0) {
            throw Error("AC-3 block 0 lacks SNR offsets");
        }
        if (cplinu_ && br.readBit()) {
            cplfleak_ = int(br.read(3));
            cplsleak_ = int(br.read(3));
        }

        // delta bit allocation
        if (br.readBit()) {
            auto readMode = [&](Delta& d) {
                int m = int(br.read(2));
                if (m == 3) throw Error("reserved AC-3 delta bit allocation mode");
                d.mode = m;
            };
            if (cplinu_) readMode(cplDelta_);
            for (int ch = 0; ch < nfch; ++ch) readMode(delta_[ch]);
            auto readSegs = [&](Delta& d) {
                if (d.mode != 1) return;
                d.nseg = int(br.read(3));
                for (int s = 0; s <= d.nseg; ++s) {
                    d.offset[s] = int(br.read(5));
                    d.len[s] = int(br.read(4));
                    d.ba[s] = int(br.read(3));
                }
            };
            if (cplinu_) readSegs(cplDelta_);
            for (int ch = 0; ch < nfch; ++ch) readSegs(delta_[ch]);
        } else if (blk == 0) {
            cplDelta_.mode = 2;
            for (int ch = 0; ch < nfch; ++ch) delta_[ch].mode = 2;
        }

        // skip field
        if (br.readBit()) br.skip(br.read(9) * 8);

        // ---- bit allocation (recomputed every block; inputs persist within the frame) ----
        ba.sdecay = kSlowDec[sdcycod_];
        ba.fdecay = kFastDec[fdcycod_];
        ba.sgain = kSlowGain[sgaincod_];
        ba.dbknee = kDbPerBit[dbpbcod_];
        ba.floor = kFloor[floorcod_];
        bool allZero = csnroffst_ == 0;
        for (int ch = 0; ch < nfch && allZero; ++ch) allZero = fsnroffst_[ch] == 0;
        if (cplinu_ && fsnroffst_[kCpl]) allZero = false;
        if (lfeon && fsnroffst_[kLfe]) allZero = false;
        auto snr = [&](int slot) { return (((csnroffst_ - 15) << 4) + fsnroffst_[slot]) << 2; };
        Delta none;
        for (int ch = 0; ch < nfch; ++ch) {
            std::memset(bap_[ch], 0, 256);
            if (!allZero)
                computeBap(ba, exp_[ch], 0, endmant_[ch], kFastGain[fgaincod_[ch]], snr(ch), 0, 0, false, delta_[ch],
                           bap_[ch]);
        }
        if (cplinu_) {
            std::memset(bap_[kCpl], 0, 256);
            if (!allZero)
                computeBap(ba, exp_[kCpl], cplstrt_, cplend_, kFastGain[fgaincod_[kCpl]], snr(kCpl),
                           (cplfleak_ << 8) + 768, (cplsleak_ << 8) + 768, false, cplDelta_, bap_[kCpl]);
        }
        if (lfeon) {
            std::memset(bap_[kLfe], 0, 256);
            if (!allZero)
                computeBap(ba, exp_[kLfe], 0, 7, kFastGain[fgaincod_[kLfe]], snr(kLfe), 0, 0, true, none, bap_[kLfe]);
        }

        // ---- mantissas ----
        Groups g;
        bool gotCpl = false;
        for (int ch = 0; ch < nfch; ++ch) {
            std::fill(coef_[ch], coef_[ch] + 256, 0.0f);
            readMantissas(br, ch, 0, endmant_[ch], g, dithflag_[ch]);
            if (cplinu_ && chincpl_[ch] && !gotCpl) {
                std::fill(coef_[kCpl], coef_[kCpl] + 256, 0.0f);
                readMantissas(br, kCpl, cplstrt_, cplend_, g, false);
                gotCpl = true;
            }
        }
        if (lfeon) {
            std::fill(coef_[kLfe], coef_[kLfe] + 256, 0.0f);
            readMantissas(br, kLfe, 0, 7, g, false);
        }

        // ---- decoupling ----
        if (cplinu_) {
            for (int ch = 0; ch < nfch; ++ch) {
                if (!chincpl_[ch]) continue;
                for (int bin = cplstrt_; bin < cplend_; ++bin) {
                    int sub = (bin - 37) / 12 - cplbegf_;
                    int band = cplBandOfSub_[sub];
                    float v;
                    if (bap_[kCpl][bin] == 0)
                        v = dithflag_[ch] ? std::ldexp(dither(), -int(exp_[kCpl][bin])) : 0.0f;
                    else
                        v = coef_[kCpl][bin];
                    v *= cplco_[ch][band];
                    if (acmod == 2 && ch == 1 && phsflginu_ && phsflg_[band]) v = -v;
                    coef_[ch][bin] = v;
                }
            }
        }

        // ---- rematrixing (2/0 mode) ----
        if (acmod == 2) {
            int limit = std::min(endmant_[0], endmant_[1]);
            if (cplinu_) limit = std::min(limit, cplstrt_);
            for (int r = 0; r < 4; ++r) {
                if (!rematflg_[r]) continue;
                int lo = kRematBands[r], hi = std::min(kRematBands[r + 1], limit);
                for (int bin = lo; bin < hi; ++bin) {
                    float l = coef_[0][bin], rr = coef_[1][bin];
                    coef_[0][bin] = l + rr;
                    coef_[1][bin] = l - rr;
                }
            }
        }

        // ---- dynamic range, inverse transform ----
        for (int ch = 0; ch < nfch; ++ch) {
            float gain = dynrng_[acmod == 0 && ch == 1 ? 1 : 0];
            if (gain != 1.0f)
                for (float& c : coef_[ch]) c *= gain;
            imdct(coef_[ch], blksw_[ch], delay_[ch], pcm_[ch]);
        }
        if (lfeon) {
            if (dynrng_[0] != 1.0f)
                for (int i = 0; i < 7; ++i) coef_[kLfe][i] *= dynrng_[0];
            imdct(coef_[kLfe], false, delay_[5], pcm_[nfch]);
        }
    }

    // Section 7.9.4: IMDCT, windowing and overlap-add (256 new samples).
    void imdct(const float* X, bool shortBlocks, float* delay, float* out) {
        const Tables& t = tables();
        const int N = 512;
        float x[512];
        const float* w = t.window;
        if (!shortBlocks) {
            std::complex<float> z[128];
            for (int k = 0; k < N / 4; ++k)
                z[k] = std::complex<float>(X[N / 2 - 2 * k - 1], X[2 * k]) * t.tw512[size_t(k)];
            t.fft128.transform(z, true);
            for (int n = 0; n < N / 4; ++n) z[n] *= t.tw512[size_t(n)];
            auto yr = [&](int i) { return z[i].real(); };
            auto yi = [&](int i) { return z[i].imag(); };
            for (int n = 0; n < N / 8; ++n) {
                x[2 * n] = -yi(N / 8 + n) * w[2 * n];
                x[2 * n + 1] = yr(N / 8 - n - 1) * w[2 * n + 1];
                x[N / 4 + 2 * n] = -yr(n) * w[N / 4 + 2 * n];
                x[N / 4 + 2 * n + 1] = yi(N / 4 - n - 1) * w[N / 4 + 2 * n + 1];
                x[N / 2 + 2 * n] = -yr(N / 8 + n) * w[N / 2 - 2 * n - 1];
                x[N / 2 + 2 * n + 1] = yi(N / 8 - n - 1) * w[N / 2 - 2 * n - 2];
                x[3 * N / 4 + 2 * n] = yi(n) * w[N / 4 - 2 * n - 1];
                x[3 * N / 4 + 2 * n + 1] = -yr(N / 4 - n - 1) * w[N / 4 - 2 * n - 2];
            }
        } else {
            std::complex<float> z1[64], z2[64];
            for (int k = 0; k < N / 8; ++k) {
                // X1[k] = X[2k], X2[k] = X[2k+1]
                float a1 = X[2 * (N / 4 - 2 * k - 1)], b1 = X[2 * (2 * k)];
                float a2 = X[2 * (N / 4 - 2 * k - 1) + 1], b2 = X[2 * (2 * k) + 1];
                z1[k] = std::complex<float>(a1, b1) * t.tw256[size_t(k)];
                z2[k] = std::complex<float>(a2, b2) * t.tw256[size_t(k)];
            }
            t.fft64.transform(z1, true);
            t.fft64.transform(z2, true);
            for (int n = 0; n < N / 8; ++n) {
                z1[n] *= t.tw256[size_t(n)];
                z2[n] *= t.tw256[size_t(n)];
            }
            for (int n = 0; n < N / 8; ++n) {
                x[2 * n] = -z1[n].imag() * w[2 * n];
                x[2 * n + 1] = z1[N / 8 - n - 1].real() * w[2 * n + 1];
                x[N / 4 + 2 * n] = -z1[n].real() * w[N / 4 + 2 * n];
                x[N / 4 + 2 * n + 1] = z1[N / 8 - n - 1].imag() * w[N / 4 + 2 * n + 1];
                x[N / 2 + 2 * n] = -z2[n].real() * w[N / 2 - 2 * n - 1];
                x[N / 2 + 2 * n + 1] = z2[N / 8 - n - 1].imag() * w[N / 2 - 2 * n - 2];
                x[3 * N / 4 + 2 * n] = z2[n].imag() * w[N / 4 - 2 * n - 1];
                x[3 * N / 4 + 2 * n + 1] = -z2[N / 8 - n - 1].real() * w[N / 4 - 2 * n - 2];
            }
        }
        for (int n = 0; n < N / 2; ++n) {
            out[n] = 2.0f * (x[n] + delay[n]);
            delay[n] = x[N / 2 + n];
        }
    }

    std::vector<uint8_t> buf_;
    int channels_ = 0, acmod_ = 0, lfe_ = 0;
    uint32_t rate_ = 0;
    uint32_t mask_ = 0;
    std::vector<int> map_;
    long decoded_ = 0;
    int errors_ = 0;
    std::string firstError_;
};

}  // namespace

std::unique_ptr<Decoder> createAc3Decoder(const StreamInfo& stream) { return std::make_unique<Ac3Decoder>(stream); }

}  // namespace ac
