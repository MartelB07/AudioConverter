// AAC-LC decoder (ISO/IEC 14496-3 subpart 4, low-complexity profile).
//
// Supports: raw frames with an AudioSpecificConfig (MP4, MKV, FLV) and ADTS streams
// (MPEG-TS, .aac files); mono to 7.1; long/short/start/stop windows; sine and KBD
// windows; M/S and intensity stereo; PNS; TNS; pulse data.
// HE-AAC (SBR/PS) streams are decoded at their AAC-LC core rate (SBR arrives in Phase 4).
// Not supported: Main/LTP prediction, SSR gain control, coupling channels, 960-sample frames.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "core/BitReader.h"
#include "decode/Decoder.h"
#include "decode/Vlc.h"
#include "decode/aac/AacHuffmanTables.h"
#include "decode/aac/AacTables.h"
#include "dsp/Mdct.h"

namespace ac {

namespace {

using aac::kScalefactorBook;
using aac::kSpectrumBooks;

constexpr double kPi = 3.14159265358979323846;
using aac::BandTables;
using aac::bandTables;
using aac::kSampleRates;
using aac::samplingIndexForRate;

enum : int { ZERO_HCB = 0, ESC_HCB = 11, NOISE_HCB = 13, INTENSITY_HCB2 = 14, INTENSITY_HCB = 15 };
enum : int { ONLY_LONG = 0, LONG_START = 1, EIGHT_SHORT = 2, LONG_STOP = 3 };

// Tables shared by all decoder instances.
struct Shared {
    Vlc spec[11];
    Vlc scf;
    float pow43[8192];
    float pow2sf[256];  // 2^(0.25 * (sf - 100))
    float sineLong[1024], sineShort[128], kbdLong[1024], kbdShort[128];
    Imdct imdLong{2048}, imdShort{256};

    static void kbd(float* w, int n /* full window length */, double alpha) {
        // Rising half of a Kaiser-Bessel-derived window.
        auto bessel = [](double x) {
            double sum = 1, term = 1;
            for (int k = 1; k < 50; ++k) {
                term *= (x / 2) / k;
                sum += term * term;
            }
            return sum;
        };
        int half = n / 2;
        std::vector<double> kw(size_t(half) + 1);
        double total = 0;
        for (int i = 0; i <= half; ++i) {
            double t = (i - half / 2.0) / (half / 2.0);
            kw[size_t(i)] = bessel(kPi * alpha * std::sqrt(std::max(0.0, 1.0 - t * t)));
            total += kw[size_t(i)];
        }
        double acc = 0;
        for (int i = 0; i < half; ++i) {
            acc += kw[size_t(i)];
            w[i] = float(std::sqrt(acc / total));
        }
    }

    Shared() {
        for (int i = 0; i < 11; ++i)
            spec[i].build(kSpectrumBooks[i].codes, kSpectrumBooks[i].lens, kSpectrumBooks[i].count);
        scf.build(kScalefactorBook.codes, kScalefactorBook.lens, kScalefactorBook.count);
        for (int i = 0; i < 8192; ++i) pow43[i] = float(std::pow(double(i), 4.0 / 3.0));
        for (int i = 0; i < 256; ++i) pow2sf[i] = float(std::pow(2.0, 0.25 * (i - 100)));
        for (int i = 0; i < 1024; ++i) sineLong[i] = float(std::sin(kPi / 2048 * (i + 0.5)));
        for (int i = 0; i < 128; ++i) sineShort[i] = float(std::sin(kPi / 256 * (i + 0.5)));
        kbd(kbdLong, 2048, 4.0);
        kbd(kbdShort, 256, 6.0);
    }
};

const Shared& shared() {
    static const Shared s;
    return s;
}

struct Config {
    int aot = 0;
    int sfIndex = -1;
    uint32_t sampleRate = 0;
    int chanConfig = 0;
    int pceChannels = 0;
    bool sbr = false;
    bool ps = false;
};

void skipPce(BitReader& br, int& channels) {
    br.skip(4 + 2 + 4);  // tag, object type, sampling index
    int front = int(br.read(4)), side = int(br.read(4)), back = int(br.read(4));
    int lfe = int(br.read(2)), assoc = int(br.read(3)), cc = int(br.read(4));
    if (br.readBit()) br.skip(4);
    if (br.readBit()) br.skip(4);
    if (br.readBit()) br.skip(3);
    channels = 0;
    for (int i = 0; i < front + side + back; ++i) channels += br.readBit() ? 2 : 1, br.skip(4);
    channels += lfe;
    br.skip(size_t(lfe) * 4 + size_t(assoc) * 4 + size_t(cc) * 5);
    br.alignToByte();
    br.skip(size_t(br.read(8)) * 8);
}

Config parseAudioSpecificConfig(const std::vector<uint8_t>& asc) {
    BitReader br(asc.data(), asc.size());
    Config c;
    auto readAot = [&] {
        int a = int(br.read(5));
        return a == 31 ? 32 + int(br.read(6)) : a;
    };
    auto readRate = [&](int& idx) -> uint32_t {
        idx = int(br.read(4));
        if (idx == 15) {
            uint32_t r = br.read(24);
            idx = samplingIndexForRate(r);
            return r;
        }
        return idx < 13 ? uint32_t(kSampleRates[idx]) : 0;
    };
    c.aot = readAot();
    c.sampleRate = readRate(c.sfIndex);
    c.chanConfig = int(br.read(4));
    if (c.aot == 5 || c.aot == 29) {
        c.sbr = true;
        c.ps = c.aot == 29;
        int extIdx;
        readRate(extIdx);
        c.aot = readAot();
    }
    try {
        if (c.aot == 1 || c.aot == 2 || c.aot == 3 || c.aot == 4) {
            if (br.readBit()) throw UnsupportedError("AAC with 960-sample frames is not supported");
            if (br.readBit()) br.skip(14);  // dependsOnCoreCoder
            br.readBit();                   // extensionFlag
            if (c.chanConfig == 0) skipPce(br, c.pceChannels);
        }
        // Backward-compatible explicit SBR/PS signalling.
        if (!c.sbr && br.bitsLeft() >= 16 && br.read(11) == 0x2B7) {
            if (readAot() == 5 && br.readBit()) {
                c.sbr = true;
                int extIdx;
                readRate(extIdx);
                if (br.bitsLeft() >= 12 && br.read(11) == 0x548) c.ps = br.readBit();
            }
        }
    } catch (const UnsupportedError&) {
        throw;
    } catch (const Error&) {
        // Trailing fields are optional; the core configuration is already known.
    }
    return c;
}

struct AdtsHeader {
    int profile, sfIndex, chanConfig, frameLength, headerLength, numBlocks;
    bool crc;
};

bool parseAdts(const uint8_t* p, size_t n, AdtsHeader& h) {
    if (n < 7 || p[0] != 0xFF || (p[1] & 0xF6) != 0xF0) return false;
    h.crc = !(p[1] & 1);
    h.profile = p[2] >> 6;
    h.sfIndex = (p[2] >> 2) & 15;
    h.chanConfig = ((p[2] & 1) << 2) | (p[3] >> 6);
    h.frameLength = ((p[3] & 3) << 11) | (p[4] << 3) | (p[5] >> 5);
    h.numBlocks = (p[6] & 3) + 1;
    h.headerLength = h.crc ? 9 : 7;
    return h.sfIndex < 13 && h.frameLength >= h.headerLength;
}

struct Tns {
    int nFilt[8];
    int length[8][4], order[8][4];
    bool down[8][4];
    float lpc[8][4][33];
};

struct Ics {
    int windowSequence = 0, windowShape = 0, maxSfb = 0, numWindows = 1, numGroups = 1;
    int groupLen[8] = {1};
    const uint16_t* swb = nullptr;
    int numSwb = 0;
    int tnsMaxBands = 0;
    uint8_t cb[8][64];
    int sf[8][64];
    bool tnsPresent = false;
    Tns tns;
    uint32_t noiseSeed[8][64];
    alignas(16) float coef[1024];
};

struct ChannelState {
    float overlap[1024] = {};
    int prevShape = 0;
};

class AacDecoder : public Decoder {
public:
    explicit AacDecoder(const StreamInfo& s) : sh_(shared()) {
        if (!s.codecPrivate.empty()) {
            cfg_ = parseAudioSpecificConfig(s.codecPrivate);
            checkConfig(cfg_);
            haveConfig_ = true;
        }
        adtsMode_ = !haveConfig_;
        if (s.channels) expectedChannels_ = s.channels;
    }

    void decode(const Packet& pkt, AudioBuffer& out) override {
        out.samples.clear();
        const uint8_t* p = pkt.data.data();
        size_t n = pkt.data.size();
        if (!adtsMode_) {
            AdtsHeader h;
            // Some muxers store ADTS frames inside MP4/MKV; accept them.
            if (parseAdts(p, n, h) && size_t(h.frameLength) == n) {
                decodeAdtsFrame(p, h, out);
            } else {
                decodeGuarded(p, n, out);
            }
            return;
        }
        buf_.insert(buf_.end(), p, p + n);
        processAdts(out, false);
    }

    void flush(AudioBuffer& out) override {
        out.samples.clear();
        if (adtsMode_) processAdts(out, true);
    }

private:
    void checkConfig(const Config& c) {
        if (c.aot == 1) throw UnsupportedError("AAC Main profile is not supported (only AAC-LC and HE-AAC)");
        if (c.aot == 3) throw UnsupportedError("AAC SSR profile is not supported");
        if (c.aot == 4) throw UnsupportedError("AAC LTP profile is not supported");
        if (c.aot != 2) throw UnsupportedError("AAC object type " + std::to_string(c.aot) + " is not supported");
        if (c.sfIndex < 0 || c.sfIndex > 12) throw Error("AAC stream has an invalid sample rate");
        if (c.sbr)
            warnOnce(std::string("this is HE-AAC") + (c.ps ? " v2" : "") +
                     "; the high-frequency (SBR) part is not supported yet, so the audio is decoded at " +
                     std::to_string(c.sampleRate) + " Hz with reduced treble" + (c.ps ? " and in mono" : ""));
        tables_ = bandTables(c.sfIndex);
    }

    // ---------------- ADTS ----------------
    void processAdts(AudioBuffer& out, bool atEnd) {
        size_t pos = 0;
        while (buf_.size() - pos >= 7) {
            AdtsHeader h;
            if (!parseAdts(&buf_[pos], buf_.size() - pos, h)) {
                ++pos;
                continue;
            }
            size_t end = pos + size_t(h.frameLength);
            if (end > buf_.size()) {
                if (atEnd) pos = buf_.size();  // incomplete final frame
                break;
            }
            // Guard against false sync words: the next frame should start right after this one.
            if (end + 2 <= buf_.size() && !(buf_[end] == 0xFF && (buf_[end + 1] & 0xF6) == 0xF0)) {
                ++pos;
                continue;
            }
            if (end + 2 > buf_.size() && !atEnd && end != buf_.size()) break;
            decodeAdtsFrame(&buf_[pos], h, out);
            pos = end;
        }
        buf_.erase(buf_.begin(), buf_.begin() + long(pos));
    }

    void decodeAdtsFrame(const uint8_t* p, const AdtsHeader& h, AudioBuffer& out) {
        Config c;
        c.aot = h.profile + 1;
        c.sfIndex = h.sfIndex;
        c.sampleRate = uint32_t(kSampleRates[h.sfIndex]);
        c.chanConfig = h.chanConfig;
        if (!haveConfig_ || c.aot != cfg_.aot || c.sfIndex != cfg_.sfIndex || c.chanConfig != cfg_.chanConfig) {
            if (haveConfig_ && decodedFrames_ > 0 && c.sfIndex != cfg_.sfIndex) {
                warnOnce("the AAC stream changes sample rate partway through; later audio may play at the wrong speed");
            }
            checkConfig(c);
            cfg_ = c;
            haveConfig_ = true;
        }
        size_t payload = size_t(h.frameLength - h.headerLength);
        const uint8_t* data = p + h.headerLength;
        if (h.numBlocks == 1 || !h.crc) {
            BitReader br(data, payload);
            for (int b = 0; b < h.numBlocks; ++b) decodeGuardedBlock(br, out);
        } else {
            // Multiple blocks with CRC: positions table precedes the blocks; decode sequentially.
            BitReader br(data, payload);
            try {
                br.skip(size_t(h.numBlocks - 1) * 16);
            } catch (const Error&) {
                return;
            }
            for (int b = 0; b < h.numBlocks; ++b) {
                decodeGuardedBlock(br, out);
                try {
                    br.skip(16);
                } catch (const Error&) {
                    break;
                }
            }
        }
    }

    // ---------------- frame / error handling ----------------
    void decodeGuarded(const uint8_t* p, size_t n, AudioBuffer& out) {
        BitReader br(p, n);
        decodeGuardedBlock(br, out);
    }

    void decodeGuardedBlock(BitReader& br, AudioBuffer& out) {
        size_t before = out.samples.size();
        try {
            decodeRawDataBlock(br, out);
            ++decodedFrames_;
            consecutiveErrors_ = 0;
        } catch (const UnsupportedError&) {
            throw;
        } catch (const Error& e) {
            out.samples.resize(before);
            ++consecutiveErrors_;
            if (decodedFrames_ == 0 && consecutiveErrors_ >= 8)
                throw Error(std::string("could not decode the AAC audio (") + e.what() + ")");
            if (outChannels_ > 0) {
                out.sampleRate = cfg_.sampleRate;
                out.channels = uint16_t(outChannels_);
                out.channelMask = outMask_;
                out.samples.resize(before + 1024 * size_t(outChannels_), 0.0f);
            }
            warnOnce("some damaged AAC frames were replaced with silence");
        }
    }

    // ---------------- syntax ----------------
    void decodeRawDataBlock(BitReader& br, AudioBuffer& out) {
        int chanIndex = 0;
        elementChannels_.clear();
        for (;;) {
            int id = int(br.read(3));
            if (id == 7) break;  // END
            switch (id) {
                case 0:    // SCE
                case 3: {  // LFE
                    br.skip(4);
                    Ics& ics = icsFor(chanIndex);
                    decodeIcs(br, ics, false);
                    finishSingle(ics);
                    reconstruct(ics, chanIndex);
                    elementChannels_.push_back(chanIndex++);
                    break;
                }
                case 1: {  // CPE
                    br.skip(4);
                    Ics& l = icsFor(chanIndex);
                    Ics& r = icsFor(chanIndex + 1);
                    bool common = br.readBit();
                    int msPresent = 0;
                    uint8_t msUsed[8][64] = {};
                    if (common) {
                        decodeIcsInfo(br, l);
                        copyInfo(l, r);
                        msPresent = int(br.read(2));
                        if (msPresent == 1) {
                            for (int g = 0; g < l.numGroups; ++g)
                                for (int sfb = 0; sfb < l.maxSfb; ++sfb) msUsed[g][sfb] = uint8_t(br.read(1));
                        } else if (msPresent == 2) {
                            std::memset(msUsed, 1, sizeof msUsed);
                        } else if (msPresent == 3) {
                            throw Error("reserved ms_mask_present value");
                        }
                    }
                    decodeIcs(br, l, common);
                    decodeIcs(br, r, common);
                    finishPair(l, r, msPresent, msUsed);
                    reconstruct(l, chanIndex);
                    reconstruct(r, chanIndex + 1);
                    elementChannels_.push_back(chanIndex);
                    elementChannels_.push_back(chanIndex + 1);
                    chanIndex += 2;
                    break;
                }
                case 2: throw Error("AAC coupling channel elements are not supported");
                case 4: {  // DSE
                    br.skip(4);
                    bool align = br.readBit();
                    int count = int(br.read(8));
                    if (count == 255) count += int(br.read(8));
                    if (align) br.alignToByte();
                    br.skip(size_t(count) * 8);
                    break;
                }
                case 5: {  // PCE
                    int ch = 0;
                    skipPce(br, ch);
                    break;
                }
                case 6: {  // FIL
                    int count = int(br.read(4));
                    if (count == 15) count += int(br.read(8)) - 1;
                    if (count > 0) {
                        int type = int(br.peek(4));
                        if (type == 13 || type == 14) sbrSeen();
                    }
                    br.skip(size_t(count) * 8);
                    break;
                }
                default: break;
            }
            if (chanIndex > 48) throw Error("too many AAC channels");
        }
        br.alignToByte();
        emit(chanIndex, out);
    }

    void sbrSeen() {
        if (!cfg_.sbr) {
            cfg_.sbr = true;
            warnOnce("this is HE-AAC; the high-frequency (SBR) part is not supported yet, so the audio is decoded at " +
                     std::to_string(cfg_.sampleRate) + " Hz with reduced treble");
        }
    }

    Ics& icsFor(int ch) {
        while (int(ics_.size()) <= ch) ics_.push_back(std::make_unique<Ics>());
        while (int(state_.size()) <= ch) state_.emplace_back();
        return *ics_[size_t(ch)];
    }

    static void copyInfo(const Ics& from, Ics& to) {
        to.windowSequence = from.windowSequence;
        to.windowShape = from.windowShape;
        to.maxSfb = from.maxSfb;
        to.numWindows = from.numWindows;
        to.numGroups = from.numGroups;
        std::memcpy(to.groupLen, from.groupLen, sizeof to.groupLen);
        to.swb = from.swb;
        to.numSwb = from.numSwb;
        to.tnsMaxBands = from.tnsMaxBands;
    }

    void decodeIcsInfo(BitReader& br, Ics& ics) {
        br.readBit();  // reserved
        ics.windowSequence = int(br.read(2));
        ics.windowShape = int(br.read(1));
        if (ics.windowSequence == EIGHT_SHORT) {
            ics.maxSfb = int(br.read(4));
            int grouping = int(br.read(7));
            ics.numWindows = 8;
            ics.numGroups = 1;
            ics.groupLen[0] = 1;
            for (int i = 0; i < 7; ++i) {
                if (grouping & (1 << (6 - i))) {
                    ics.groupLen[ics.numGroups - 1]++;
                } else {
                    ics.groupLen[ics.numGroups++] = 1;
                }
            }
            ics.swb = tables_.shortOff;
            ics.numSwb = tables_.numShort;
            ics.tnsMaxBands = tables_.tnsMaxShort;
        } else {
            ics.maxSfb = int(br.read(6));
            ics.numWindows = 1;
            ics.numGroups = 1;
            ics.groupLen[0] = 1;
            // Main/LTP streams are rejected from their config; in AAC-LC this flag means a damaged frame.
            if (br.readBit()) throw Error("damaged AAC frame (prediction flag set)");
            ics.swb = tables_.longOff;
            ics.numSwb = tables_.numLong;
            ics.tnsMaxBands = tables_.tnsMaxLong;
        }
        if (ics.maxSfb > ics.numSwb) throw Error("max_sfb out of range");
    }

    void decodeIcs(BitReader& br, Ics& ics, bool commonWindow) {
        int globalGain = int(br.read(8));
        if (!commonWindow) decodeIcsInfo(br, ics);
        const bool isShort = ics.windowSequence == EIGHT_SHORT;

        // section_data
        const int sectBits = isShort ? 3 : 5;
        const int sectEsc = (1 << sectBits) - 1;
        for (int g = 0; g < ics.numGroups; ++g) {
            int k = 0;
            while (k < ics.maxSfb) {
                int cb = int(br.read(4));
                if (cb == 12) throw Error("reserved AAC codebook");
                int len = 0, incr;
                while ((incr = int(br.read(sectBits))) == sectEsc) len += sectEsc;
                len += incr;
                if (k + len > ics.maxSfb) throw Error("AAC section too long");
                for (int i = 0; i < len; ++i) ics.cb[g][k + i] = uint8_t(cb);
                k += len;
            }
            for (int sfb = ics.maxSfb; sfb < 64; ++sfb) ics.cb[g][sfb] = ZERO_HCB;
        }

        // scale_factor_data
        int sf = globalGain, isPos = 0, noiseNrg = globalGain - 90;
        bool firstNoise = true;
        for (int g = 0; g < ics.numGroups; ++g) {
            for (int sfb = 0; sfb < ics.maxSfb; ++sfb) {
                int cb = ics.cb[g][sfb];
                if (cb == ZERO_HCB) {
                    ics.sf[g][sfb] = 0;
                } else if (cb == INTENSITY_HCB || cb == INTENSITY_HCB2) {
                    isPos += sh_.scf.decode(br) - 60;
                    ics.sf[g][sfb] = isPos;
                } else if (cb == NOISE_HCB) {
                    if (firstNoise) {
                        firstNoise = false;
                        noiseNrg += int(br.read(9)) - 256;
                    } else {
                        noiseNrg += sh_.scf.decode(br) - 60;
                    }
                    ics.sf[g][sfb] = noiseNrg;
                } else {
                    sf += sh_.scf.decode(br) - 60;
                    if (sf < 0 || sf > 255) throw Error("AAC scalefactor out of range");
                    ics.sf[g][sfb] = sf;
                }
            }
        }

        // pulse_data
        bool pulse = br.readBit();
        int numPulse = 0, pulseStart = 0, pulseOffset[4] = {}, pulseAmp[4] = {};
        if (pulse) {
            if (isShort) throw Error("pulse data in a short window");
            numPulse = int(br.read(2)) + 1;
            pulseStart = int(br.read(6));
            for (int i = 0; i < numPulse; ++i) {
                pulseOffset[i] = int(br.read(5));
                pulseAmp[i] = int(br.read(4));
            }
        }

        // tns_data
        ics.tnsPresent = br.readBit();
        if (ics.tnsPresent) decodeTns(br, ics);

        if (br.readBit()) throw Error("damaged AAC frame (gain control flag set)");  // SSR is rejected from its config

        // spectral_data
        int quant[1024];
        std::memset(quant, 0, sizeof quant);
        int winBase = 0;
        for (int g = 0; g < ics.numGroups; ++g) {
            for (int sfb = 0; sfb < ics.maxSfb; ++sfb) {
                int cb = ics.cb[g][sfb];
                if (cb == ZERO_HCB || cb >= NOISE_HCB) continue;
                const Vlc& book = sh_.spec[cb - 1];
                int start = ics.swb[sfb], end = ics.swb[sfb + 1];
                for (int w = 0; w < ics.groupLen[g]; ++w) {
                    int* q = quant + (winBase + w) * 128;
                    for (int k = start; k < end;) {
                        int idx = book.decode(br);
                        if (cb <= 4) {
                            int v[4];
                            if (cb <= 2) {
                                v[0] = idx / 27 - 1;
                                v[1] = (idx / 9) % 3 - 1;
                                v[2] = (idx / 3) % 3 - 1;
                                v[3] = idx % 3 - 1;
                            } else {
                                v[0] = idx / 27;
                                v[1] = (idx / 9) % 3;
                                v[2] = (idx / 3) % 3;
                                v[3] = idx % 3;
                                for (int& x : v)
                                    if (x && br.readBit()) x = -x;
                            }
                            for (int j = 0; j < 4; ++j) q[k + j] = v[j];
                            k += 4;
                        } else {
                            int y, z;
                            if (cb <= 6) {
                                y = idx / 9 - 4;
                                z = idx % 9 - 4;
                            } else {
                                int mod = cb <= 8 ? 8 : cb <= 10 ? 13 : 17;
                                y = idx / mod;
                                z = idx % mod;
                                bool sy = y && br.readBit();
                                bool sz = z && br.readBit();
                                if (cb == ESC_HCB) {
                                    if (y == 16) y = readEscape(br);
                                    if (z == 16) z = readEscape(br);
                                }
                                if (sy) y = -y;
                                if (sz) z = -z;
                            }
                            q[k] = y;
                            q[k + 1] = z;
                            k += 2;
                        }
                    }
                }
            }
            winBase += ics.groupLen[g];
        }

        if (pulse) {
            if (pulseStart >= ics.numSwb) throw Error("pulse start out of range");
            int k = ics.swb[pulseStart];
            for (int i = 0; i < numPulse; ++i) {
                k += pulseOffset[i];
                if (k >= 1024) throw Error("pulse offset out of range");
                if (quant[k] > 0) quant[k] += pulseAmp[i];
                else quant[k] -= pulseAmp[i];
            }
        }

        // dequantisation (noise and intensity bands are filled in later)
        std::memset(ics.coef, 0, sizeof ics.coef);
        winBase = 0;
        for (int g = 0; g < ics.numGroups; ++g) {
            for (int sfb = 0; sfb < ics.maxSfb; ++sfb) {
                int cb = ics.cb[g][sfb];
                if (cb == ZERO_HCB || cb >= NOISE_HCB) continue;
                float gain = sh_.pow2sf[ics.sf[g][sfb]];
                for (int w = 0; w < ics.groupLen[g]; ++w) {
                    int base = (winBase + w) * 128;
                    for (int k = ics.swb[sfb]; k < ics.swb[sfb + 1]; ++k) {
                        int v = quant[base + k];
                        if (!v) continue;
                        int a = v < 0 ? -v : v;
                        float m = a < 8192 ? sh_.pow43[a] : float(std::pow(double(a), 4.0 / 3.0));
                        ics.coef[base + k] = (v < 0 ? -m : m) * gain;
                    }
                }
            }
            winBase += ics.groupLen[g];
        }
    }

    static int readEscape(BitReader& br) {
        int n = 0;
        while (br.readBit()) {
            if (++n > 8) throw Error("AAC escape code too long");
        }
        return (1 << (n + 4)) + int(br.read(n + 4));
    }

    void decodeTns(BitReader& br, Ics& ics) {
        const bool isShort = ics.windowSequence == EIGHT_SHORT;
        for (int w = 0; w < ics.numWindows; ++w) {
            int nf = int(br.read(isShort ? 1 : 2));
            ics.tns.nFilt[w] = nf;
            if (!nf) continue;
            int coefRes = int(br.read(1));
            for (int f = 0; f < nf; ++f) {
                ics.tns.length[w][f] = int(br.read(isShort ? 4 : 6));
                int order = int(br.read(isShort ? 3 : 5));
                ics.tns.order[w][f] = order;
                if (!order) continue;
                ics.tns.down[w][f] = br.readBit();
                int compress = int(br.read(1));
                int resBits = coefRes + 3;
                int bits = resBits - compress;
                double iqfac = ((1 << (resBits - 1)) - 0.5) / (kPi / 2);
                double iqfacM = ((1 << (resBits - 1)) + 0.5) / (kPi / 2);
                double tmp[32];
                for (int i = 0; i < order; ++i) {
                    int c = br.readSigned(bits);
                    tmp[i] = std::sin(c / (c >= 0 ? iqfac : iqfacM));
                }
                // reflection coefficients -> LPC
                double a[33] = {1.0}, b[33];
                for (int m = 1; m <= order; ++m) {
                    for (int i = 1; i < m; ++i) b[i] = a[i] + tmp[m - 1] * a[m - i];
                    for (int i = 1; i < m; ++i) a[i] = b[i];
                    a[m] = tmp[m - 1];
                }
                for (int i = 0; i <= order; ++i) ics.tns.lpc[w][f][i] = float(a[i]);
            }
        }
    }

    // ---------------- spectral processing ----------------
    float nextRandom() {
        rng_ = rng_ * 1664525u + 1013904223u;
        return float(int32_t(rng_)) / 2147483648.0f;
    }

    void fillNoise(Ics& ics, int g, int sfb, int winBase) {
        int start = ics.swb[sfb], end = ics.swb[sfb + 1];
        float scale = float(std::pow(2.0, 0.25 * ics.sf[g][sfb]));
        for (int w = 0; w < ics.groupLen[g]; ++w) {
            float* c = ics.coef + (winBase + w) * 128;
            double energy = 0;
            for (int k = start; k < end; ++k) {
                c[k] = nextRandom();
                energy += double(c[k]) * c[k];
            }
            float norm = energy > 0 ? float(scale / std::sqrt(energy)) : 0.0f;
            for (int k = start; k < end; ++k) c[k] *= norm;
        }
    }

    void finishSingle(Ics& ics) {
        int winBase = 0;
        for (int g = 0; g < ics.numGroups; ++g) {
            for (int sfb = 0; sfb < ics.maxSfb; ++sfb)
                if (ics.cb[g][sfb] == NOISE_HCB) fillNoise(ics, g, sfb, winBase);
            winBase += ics.groupLen[g];
        }
        applyTns(ics);
    }

    void finishPair(Ics& l, Ics& r, int msPresent, const uint8_t msUsed[8][64]) {
        int winBase = 0;
        for (int g = 0; g < l.numGroups; ++g) {
            for (int sfb = 0; sfb < l.maxSfb; ++sfb) {
                int cbl = l.cb[g][sfb], cbr = r.cb[g][sfb];
                int start = l.swb[sfb], end = l.swb[sfb + 1];
                // PNS (correlated noise when both channels are noise and M/S is on)
                if (cbl == NOISE_HCB) {
                    l.noiseSeed[g][sfb] = rng_;
                    fillNoise(l, g, sfb, winBase);
                }
                if (cbr == NOISE_HCB) {
                    if (cbl == NOISE_HCB && msPresent && msUsed[g][sfb]) {
                        uint32_t saved = rng_;
                        rng_ = l.noiseSeed[g][sfb];
                        fillNoise(r, g, sfb, winBase);
                        rng_ = saved;
                    } else {
                        fillNoise(r, g, sfb, winBase);
                    }
                }
                for (int w = 0; w < l.groupLen[g]; ++w) {
                    float* a = l.coef + (winBase + w) * 128;
                    float* b = r.coef + (winBase + w) * 128;
                    if (cbr == INTENSITY_HCB || cbr == INTENSITY_HCB2) {
                        float scale = float(std::pow(2.0, -0.25 * r.sf[g][sfb]));
                        if (cbr == INTENSITY_HCB2) scale = -scale;
                        if (msPresent == 1 && msUsed[g][sfb]) scale = -scale;
                        for (int k = start; k < end; ++k) b[k] = a[k] * scale;
                    } else if (msPresent && msUsed[g][sfb] && cbl < NOISE_HCB && cbr < NOISE_HCB) {
                        for (int k = start; k < end; ++k) {
                            float x = a[k], y = b[k];
                            a[k] = x + y;
                            b[k] = x - y;
                        }
                    }
                }
            }
            winBase += l.groupLen[g];
        }
        applyTns(l);
        applyTns(r);
    }

    void applyTns(Ics& ics) {
        if (!ics.tnsPresent) return;
        const int maxBand = std::min(ics.tnsMaxBands, ics.maxSfb);
        for (int w = 0; w < ics.numWindows; ++w) {
            float* spec = ics.coef + w * 128;
            int bottom = ics.numSwb;
            for (int f = 0; f < ics.tns.nFilt[w]; ++f) {
                int top = bottom;
                bottom = std::max(top - ics.tns.length[w][f], 0);
                int order = ics.tns.order[w][f];
                if (!order) continue;
                int start = ics.swb[std::min(bottom, maxBand)];
                int end = ics.swb[std::min(top, maxBand)];
                int size = end - start;
                if (size <= 0) continue;
                int inc = 1;
                if (ics.tns.down[w][f]) {
                    inc = -1;
                    start = end - 1;
                }
                const float* lpc = ics.tns.lpc[w][f];
                float state[32] = {};
                float* p = spec + start;
                for (int i = 0; i < size; ++i, p += inc) {
                    float y = *p;
                    for (int j = 0; j < order; ++j) y -= lpc[j + 1] * state[j];
                    for (int j = order - 1; j > 0; --j) state[j] = state[j - 1];
                    state[0] = y;
                    *p = y;
                }
            }
        }
    }

    // ---------------- filterbank ----------------
    const float* riseLong(int shape) const { return shape ? sh_.kbdLong : sh_.sineLong; }
    const float* riseShort(int shape) const { return shape ? sh_.kbdShort : sh_.sineShort; }

    void reconstruct(Ics& ics, int ch) {
        ChannelState& st = state_[size_t(ch)];
        float* outCh = timeOut(ch);
        float buf[2048];
        const int prev = st.prevShape, cur = ics.windowShape;
        // IMDCT output scaled by 2/N (spec), then to float full scale (/32768).
        if (ics.windowSequence != EIGHT_SHORT) {
            sh_.imdLong.compute(ics.coef, buf);
            const float scale = 2.0f / 2048.0f / 32768.0f;
            const float* rl = riseLong(prev);
            const float* fl = riseLong(cur);
            const float* fs = riseShort(cur);
            const float* rs = riseShort(prev);
            switch (ics.windowSequence) {
                case ONLY_LONG:
                    for (int i = 0; i < 1024; ++i) buf[i] *= rl[i] * scale;
                    for (int i = 0; i < 1024; ++i) buf[1024 + i] *= fl[1023 - i] * scale;
                    break;
                case LONG_START:
                    for (int i = 0; i < 1024; ++i) buf[i] *= rl[i] * scale;
                    for (int i = 1024; i < 1472; ++i) buf[i] *= scale;
                    for (int i = 0; i < 128; ++i) buf[1472 + i] *= fs[127 - i] * scale;
                    for (int i = 1600; i < 2048; ++i) buf[i] = 0;
                    break;
                case LONG_STOP:
                    for (int i = 0; i < 448; ++i) buf[i] = 0;
                    for (int i = 0; i < 128; ++i) buf[448 + i] *= rs[i] * scale;
                    for (int i = 576; i < 1024; ++i) buf[i] *= scale;
                    for (int i = 0; i < 1024; ++i) buf[1024 + i] *= fl[1023 - i] * scale;
                    break;
            }
        } else {
            std::fill(buf, buf + 2048, 0.0f);
            const float scale = 2.0f / 256.0f / 32768.0f;
            float s[256];
            for (int w = 0; w < 8; ++w) {
                sh_.imdShort.compute(ics.coef + w * 128, s);
                const float* r = riseShort(w == 0 ? prev : cur);
                const float* f = riseShort(cur);
                float* dst = buf + 448 + w * 128;
                for (int i = 0; i < 128; ++i) dst[i] += s[i] * r[i] * scale;
                for (int i = 0; i < 128; ++i) dst[128 + i] += s[128 + i] * f[127 - i] * scale;
            }
        }
        for (int i = 0; i < 1024; ++i) outCh[i] = st.overlap[i] + buf[i];
        std::memcpy(st.overlap, buf + 1024, sizeof st.overlap);
        st.prevShape = cur;
    }

    float* timeOut(int ch) {
        if (int(time_.size()) < (ch + 1) * 1024) time_.resize(size_t(ch + 1) * 1024);
        return time_.data() + size_t(ch) * 1024;
    }

    // ---------------- output ----------------
    void emit(int numCh, AudioBuffer& out) {
        if (numCh == 0) throw Error("AAC frame contains no audio channels");
        if (outChannels_ == 0) {
            outChannels_ = numCh;
            setupChannelMap(numCh);
        }
        out.sampleRate = cfg_.sampleRate;
        out.channels = uint16_t(outChannels_);
        out.channelMask = outMask_;
        size_t base = out.samples.size();
        out.samples.resize(base + 1024 * size_t(outChannels_), 0.0f);
        float* o = out.samples.data() + base;
        for (int c = 0; c < outChannels_; ++c) {
            int src = map_[size_t(c)];
            if (src >= numCh) continue;  // channel missing in this frame: silence
            const float* t = time_.data() + size_t(src) * 1024;
            for (int i = 0; i < 1024; ++i) o[size_t(i) * size_t(outChannels_) + size_t(c)] = t[i];
        }
    }

    void setupChannelMap(int n) {
        // AAC element order per channel configuration -> WAV order.
        std::vector<int> m;
        uint32_t mask = 0;
        switch (n == configChannels() ? cfg_.chanConfig : -1) {
            case 1: m = {0}; mask = kSpkFC; break;
            case 2: m = {0, 1}; mask = kSpkFL | kSpkFR; break;
            case 3: m = {1, 2, 0}; mask = kSpkFL | kSpkFR | kSpkFC; break;
            case 4: m = {1, 2, 0, 3}; mask = kSpkFL | kSpkFR | kSpkFC | kSpkBC; break;
            case 5: m = {1, 2, 0, 3, 4}; mask = defaultChannelMask(5); break;
            case 6: m = {1, 2, 0, 5, 3, 4}; mask = defaultChannelMask(6); break;
            case 7: m = {3, 4, 0, 7, 5, 6, 1, 2}; mask = 0xFF; break;
            case 11: m = {1, 2, 0, 6, 5, 3, 4}; mask = defaultChannelMask(7); break;
            case 12: m = {1, 2, 0, 7, 5, 6, 3, 4}; mask = defaultChannelMask(8); break;
            default:
                for (int i = 0; i < n; ++i) m.push_back(i);
                mask = 0;
                break;
        }
        map_ = m;
        outMask_ = mask;
    }

    int configChannels() const {
        static const int kCount[16] = {0, 1, 2, 3, 4, 5, 6, 8, 0, 0, 0, 7, 8, 0, 0, 0};
        return cfg_.chanConfig == 0 ? cfg_.pceChannels : kCount[cfg_.chanConfig & 15];
    }

    const Shared& sh_;
    Config cfg_;
    BandTables tables_{};
    bool haveConfig_ = false;
    bool adtsMode_ = false;
    std::vector<uint8_t> buf_;
    std::vector<std::unique_ptr<Ics>> ics_;
    std::vector<ChannelState> state_;
    std::vector<float> time_;
    std::vector<int> elementChannels_;
    std::vector<int> map_;
    uint32_t outMask_ = 0;
    int outChannels_ = 0;
    int expectedChannels_ = 0;
    uint32_t rng_ = 0x1F2E3D4Cu;
    long decodedFrames_ = 0;
    int consecutiveErrors_ = 0;
};

}  // namespace

std::unique_ptr<Decoder> createAacDecoder(const StreamInfo& stream) { return std::make_unique<AacDecoder>(stream); }

}  // namespace ac
