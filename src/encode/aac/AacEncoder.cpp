// AAC-LC encoder (ISO/IEC 14496-3), long blocks only.
//
// Per frame (1024 samples per channel):
//   sine-windowed 2048-point MDCT -> per-band M/S decision -> simple masking model
//   (band energy spread to neighbouring bands) -> initial scalefactors that put the
//   quantisation noise a fixed distance below the masking level -> a rate loop that
//   shifts all scalefactors together until the frame fits its bit budget -> per-band
//   optimal Huffman codebook -> bitstream (SCE or CPE with common window).
// A bit reservoir lets frames borrow unused bits from earlier frames (average bitrate).
#include "encode/aac/AacEncoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "core/Types.h"
#include "decode/aac/AacHuffmanTables.h"
#include "decode/aac/AacTables.h"
#include "dsp/Mdct.h"
#include "encode/BitWriter.h"

namespace ac {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kMaxBands = 64;
// Exponent relating allowed noise to the masking level. Measured on test material:
// 1.0 (noise follows the signal) wastes bits on noise-like bands (SNR ~9 dB at 128 kb/s);
// 0.5 matches FFmpeg's AAC encoder (~33 dB); lower values drift towards flat noise.
constexpr double kNoiseExp = 0.5;

int bookMax(int cb) {
    static const int m[12] = {0, 1, 1, 2, 2, 4, 4, 7, 7, 12, 12, 8191};
    return m[cb];
}

int escapeBits(int v) {  // book 11 escape sequence for v >= 16
    int n = 0;
    while ((1 << (n + 5)) <= v) ++n;
    return 2 * n + 5;
}

// Bits to code n values (n multiple of 4) with codebook cb (1..11), including sign/escape bits.
int bandBits(const int* q, int n, int cb) {
    const aac::HuffTable& t = aac::kSpectrumBooks[cb - 1];
    int bits = 0;
    if (cb <= 4) {
        for (int j = 0; j < n; j += 4) {
            int idx;
            if (cb <= 2) {
                idx = 27 * (q[j] + 1) + 9 * (q[j + 1] + 1) + 3 * (q[j + 2] + 1) + (q[j + 3] + 1);
            } else {
                idx = 27 * std::abs(q[j]) + 9 * std::abs(q[j + 1]) + 3 * std::abs(q[j + 2]) + std::abs(q[j + 3]);
                bits += (q[j] != 0) + (q[j + 1] != 0) + (q[j + 2] != 0) + (q[j + 3] != 0);
            }
            bits += t.lens[idx];
        }
    } else if (cb <= 6) {
        for (int j = 0; j < n; j += 2) bits += t.lens[9 * (q[j] + 4) + (q[j + 1] + 4)];
    } else {
        int mod = cb <= 8 ? 8 : cb <= 10 ? 13 : 17;
        for (int j = 0; j < n; j += 2) {
            int y = std::abs(q[j]), z = std::abs(q[j + 1]);
            int yy = std::min(y, 16), zz = std::min(z, 16);
            bits += t.lens[yy * mod + zz] + (y != 0) + (z != 0);
            if (cb == 11) bits += (y >= 16 ? escapeBits(y) : 0) + (z >= 16 ? escapeBits(z) : 0);
        }
    }
    return bits;
}

void writeEscape(BitWriter& bw, int v) {
    int n = 0;
    while ((1 << (n + 5)) <= v) ++n;
    for (int i = 0; i < n; ++i) bw.putBit(1);
    bw.putBit(0);
    bw.put(uint32_t(v - (1 << (n + 4))), n + 4);
}

void writeBand(BitWriter& bw, const int* q, int n, int cb) {
    const aac::HuffTable& t = aac::kSpectrumBooks[cb - 1];
    if (cb <= 4) {
        for (int j = 0; j < n; j += 4) {
            int idx;
            if (cb <= 2) idx = 27 * (q[j] + 1) + 9 * (q[j + 1] + 1) + 3 * (q[j + 2] + 1) + (q[j + 3] + 1);
            else idx = 27 * std::abs(q[j]) + 9 * std::abs(q[j + 1]) + 3 * std::abs(q[j + 2]) + std::abs(q[j + 3]);
            bw.put(t.codes[idx], t.lens[idx]);
            if (cb > 2)
                for (int k = 0; k < 4; ++k)
                    if (q[j + k]) bw.putBit(q[j + k] < 0);
        }
    } else if (cb <= 6) {
        for (int j = 0; j < n; j += 2) {
            int idx = 9 * (q[j] + 4) + (q[j + 1] + 4);
            bw.put(t.codes[idx], t.lens[idx]);
        }
    } else {
        int mod = cb <= 8 ? 8 : cb <= 10 ? 13 : 17;
        for (int j = 0; j < n; j += 2) {
            int y = std::abs(q[j]), z = std::abs(q[j + 1]);
            int yy = std::min(y, 16), zz = std::min(z, 16);
            int idx = yy * mod + zz;
            bw.put(t.codes[idx], t.lens[idx]);
            if (y) bw.putBit(q[j] < 0);
            if (z) bw.putBit(q[j + 1] < 0);
            if (cb == 11) {
                if (y >= 16) writeEscape(bw, y);
                if (z >= 16) writeEscape(bw, z);
            }
        }
    }
}

struct Channel {
    float x[1024];          // MDCT coefficients (after M/S if used)
    int q[1024];            // quantised values
    double energy[kMaxBands];
    double allowed[kMaxBands];  // allowed noise energy per band
    double meanSqrt[kMaxBands];
    double maxAbs[kMaxBands];
    int sf0[kMaxBands];     // scalefactor from the masking model
    int sfMin[kMaxBands];   // smallest scalefactor that keeps values <= 8191
    int sf[kMaxBands];      // final scalefactors
    int cb[kMaxBands];      // codebook per band (0 = zero band)
    int bandBits[kMaxBands];
    int maxSfb = 0;
    bool silent[kMaxBands];
};

}  // namespace

struct AacEncoder::Impl {
    uint32_t rate;
    int channels;
    int bitrate;  // kbps
    int sfIndex;
    aac::BandTables bt;
    int numBands;
    const uint16_t* swb;
    int maxBand;  // bands at or above this are not coded (band limit)
    Mdct mdct{2048};
    float window[2048];
    double invStep[256];  // 1 / 2^(0.25 * (sf - 100))
    std::vector<float> prev[2];
    std::vector<float> pending;
    uint64_t inputFrames = 0, framesOut = 0;
    double reservoir = 0;
    Channel ch[2];
    bool ms[kMaxBands] = {};
    bool anyMs = false;

    Impl(uint32_t r, int c, int kbps) : rate(r), channels(c) {
        sfIndex = aac::exactSamplingIndex(r);
        if (sfIndex < 3) throw Error("AAC encoder: unsupported sample rate");
        if (c < 1 || c > 2) throw Error("AAC encoder: only mono or stereo is supported");
        // At most 6144 bits per channel per frame; at least 8 kbps per channel.
        int maxKbps = int(6144.0 * c * r / 1024 / 1000 * 0.9);
        bitrate = std::clamp(kbps, 8 * c, std::min(maxKbps, 320 * c));
        bt = aac::bandTables(sfIndex);
        numBands = bt.numLong;
        swb = bt.longOff;
        for (int i = 0; i < 2048; ++i) window[i] = float(std::sin(kPi / 2048 * (i + 0.5)));
        for (int i = 0; i < 256; ++i) invStep[i] = std::pow(2.0, -0.25 * (i - 100));
        for (int i = 0; i < c; ++i) prev[i].assign(1024, 0.0f);
        int perCh = bitrate / c;
        double cutoff = perCh >= 96 ? 20000 : perCh >= 80 ? 18000 : perCh >= 64 ? 16500 : perCh >= 48 ? 14000
                      : perCh >= 32 ? 11000 : 8000;
        cutoff = std::min(cutoff, r / 2.0);
        int cutBin = int(cutoff / (r / 2.0) * 1024);
        maxBand = numBands;
        for (int b = 0; b < numBands; ++b)
            if (swb[b] >= cutBin) {
                maxBand = b;
                break;
            }
    }

    // ---------- analysis ----------
    void transform(const float* in) {
        float buf[2048], out[1024];
        for (int c = 0; c < channels; ++c) {
            for (int i = 0; i < 1024; ++i) {
                buf[i] = prev[c][size_t(i)] * window[i];
                // x 32768: 16-bit scale; x 2: the AAC spec's forward MDCT is 2 * sum(...)
                float s = in[size_t(i * channels + c)] * 65536.0f;
                buf[1024 + i] = s * window[1024 + i];
                prev[c][size_t(i)] = s;
            }
            mdct.compute(buf, out);
            std::memcpy(ch[c].x, out, sizeof out);
            for (int k = swb[maxBand]; k < 1024; ++k) ch[c].x[k] = 0;
        }
    }

    void analyseBands(Channel& c) {
        double frameMax = 0;
        for (int b = 0; b < maxBand; ++b) {
            double e = 0, ms = 0, mx = 0;
            for (int k = swb[b]; k < swb[b + 1]; ++k) {
                double v = c.x[k];
                e += v * v;
                ms += std::sqrt(std::fabs(v));
                mx = std::max(mx, std::fabs(v));
            }
            int w = swb[b + 1] - swb[b];
            c.energy[b] = e;
            c.meanSqrt[b] = ms / w;
            c.maxAbs[b] = mx;
            frameMax = std::max(frameMax, e / w);
        }
        // Masking: energy density spread to neighbouring bands (-10 dB/band upwards,
        // -25 dB/band downwards); allowed noise sits a fixed ratio below it.
        double dens[kMaxBands], spread[kMaxBands];
        for (int b = 0; b < maxBand; ++b) dens[b] = c.energy[b] / (swb[b + 1] - swb[b]);
        for (int b = 0; b < maxBand; ++b) {
            double s = dens[b];
            for (int j = std::max(0, b - 8); j < b; ++j) s = std::max(s, dens[j] * std::pow(10.0, -1.0 * (b - j)));
            for (int j = b + 1; j < std::min(maxBand, b + 4); ++j) s = std::max(s, dens[j] * std::pow(10.0, -2.5 * (j - b)));
            spread[b] = s;
        }
        for (int b = 0; b < maxBand; ++b) {
            int w = swb[b + 1] - swb[b];
            c.silent[b] = c.energy[b] <= 0 || dens[b] < frameMax * 1e-10 || dens[b] < 1e-3;
            c.allowed[b] = spread[b] * w * 0.06;  // about -12 dB
            // smallest scalefactor whose largest quantised value still fits 8191
            double gMin = c.maxAbs[b] / std::pow(8191.0, 4.0 / 3.0);
            c.sfMin[b] = gMin > 0 ? std::clamp(int(std::ceil(100 + 4 * std::log2(gMin))), 0, 255) : 0;
            if (c.silent[b]) {
                c.sf0[b] = 255;
                continue;
            }
            // Allowed noise grows more slowly than the masking level (exponent kNoiseExp < 1),
            // so loud, tonal bands get finer resolution than quiet or noise-like ones.
            // noise per coefficient ~ 0.148 * g^1.5 * mean(sqrt|x|)  ->  solve for g
            double perCoef = std::pow(c.allowed[b] / w, kNoiseExp);
            double g = std::pow(perCoef / (0.148 * std::max(c.meanSqrt[b], 1e-9)), 2.0 / 3.0);
            c.sf0[b] = int(std::lround(100 + 4 * std::log2(std::max(g, 1e-30))));
        }
    }

    void decideMs() {
        anyMs = false;
        for (int b = 0; b < numBands; ++b) ms[b] = false;
        if (channels != 2) return;
        for (int b = 0; b < maxBand; ++b) {
            double el = 0, er = 0, em = 0, es = 0;
            for (int k = swb[b]; k < swb[b + 1]; ++k) {
                double l = ch[0].x[k], r = ch[1].x[k];
                el += l * l;
                er += r * r;
                em += 0.25 * (l + r) * (l + r);
                es += 0.25 * (l - r) * (l - r);
            }
            if (el <= 0 || er <= 0) continue;
            if (em * es < 0.8 * el * er) {
                ms[b] = true;
                anyMs = true;
                for (int k = swb[b]; k < swb[b + 1]; ++k) {
                    float l = ch[0].x[k], r = ch[1].x[k];
                    ch[0].x[k] = 0.5f * (l + r);
                    ch[1].x[k] = 0.5f * (l - r);
                }
            }
        }
    }

    // ---------- quantisation ----------
    // Quantises channel c with scalefactors sf0 + delta; fills q, sf, cb, maxSfb, bandBits.
    void quantise(Channel& c, int delta) {
        c.maxSfb = 0;
        int prevSf = -1;
        for (int b = 0; b < numBands; ++b) {
            c.cb[b] = 0;
            c.bandBits[b] = 0;
            int s = swb[b], e = swb[b + 1];
            if (b >= maxBand || c.silent[b]) {
                std::fill(c.q + s, c.q + e, 0);
                continue;
            }
            int sf = std::clamp(std::max(c.sf0[b] + delta, c.sfMin[b]), 0, 255);
            if (prevSf >= 0) sf = std::clamp(sf, prevSf - 60, prevSf + 60);
            const double inv = invStep[sf];
            int mx = 0;
            for (int k = s; k < e; ++k) {
                double a = std::fabs(c.x[k]) * inv;
                // a^0.75 = sqrt(a) * sqrt(sqrt(a)): much faster than pow() and exact enough
                double sa = std::sqrt(a);
                double r = sa * std::sqrt(sa) + 0.4054;
                int v = r >= 8191.0 ? 8191 : int(r);  // clamp before converting (no int overflow)
                c.q[k] = c.x[k] < 0 ? -v : v;
                mx = std::max(mx, v);
            }
            if (mx == 0) continue;  // quantised to nothing: zero band
            // cheapest codebook among those sized for the values (bigger books rarely win)
            static const int kFirst[] = {1, 1, 3, 5, 5, 7, 7, 7, 9, 9, 9, 9, 9};
            const int firstBook = mx <= 12 ? kFirst[mx] : 11;
            const int lastBook = std::min(11, firstBook + 3);
            int best = -1, bestBits = 1 << 30;
            for (int cb = firstBook; cb <= lastBook; ++cb) {
                if (bookMax(cb) < mx) continue;
                int bits = bandBits(c.q + s, e - s, cb);
                if (bits < bestBits) {
                    bestBits = bits;
                    best = cb;
                }
            }
            c.cb[b] = best;
            c.bandBits[b] = bestBits;
            c.sf[b] = sf;
            prevSf = sf;
            c.maxSfb = b + 1;
        }
    }

    int sectionBits(const Channel& c, int maxSfb) const {
        int bits = 0;
        for (int b = 0; b < maxSfb;) {
            int e = b;
            while (e < maxSfb && c.cb[e] == c.cb[b]) ++e;
            bits += 4 + 5 * ((e - b) / 31 + 1);
            b = e;
        }
        return bits;
    }

    int scalefactorBits(const Channel& c, int maxSfb) const {
        int bits = 0, prev = -1;
        for (int b = 0; b < maxSfb; ++b) {
            if (!c.cb[b]) continue;
            int d = prev < 0 ? 0 : c.sf[b] - prev;
            bits += aac::kScalefactorBook.lens[d + 60];
            prev = c.sf[b];
        }
        return bits;
    }

    int channelBits(const Channel& c, int maxSfb) const {
        int bits = 8 + sectionBits(c, maxSfb) + scalefactorBits(c, maxSfb) + 3;  // gain, ..., pulse/tns/gain flags
        for (int b = 0; b < maxSfb; ++b) bits += c.bandBits[b];
        return bits;
    }

    int frameBits(int delta) {
        for (int c = 0; c < channels; ++c) quantise(ch[c], delta);
        int bits = 3;  // END
        if (channels == 1) {
            bits += 3 + 4 + 11 + channelBits(ch[0], ch[0].maxSfb);
        } else {
            int m = std::max(ch[0].maxSfb, ch[1].maxSfb);
            bits += 3 + 4 + 1 + 11 + 2 + (anyMs ? m : 0);
            bits += channelBits(ch[0], m) + channelBits(ch[1], m);
        }
        return bits + 7;  // byte alignment (worst case)
    }

    // ---------- bitstream ----------
    void writeIcsInfo(BitWriter& bw, int maxSfb) const {
        bw.put(0, 1);  // reserved
        bw.put(0, 2);  // ONLY_LONG_SEQUENCE
        bw.put(0, 1);  // sine window
        bw.put(uint32_t(maxSfb), 6);
        bw.put(0, 1);  // no prediction
    }

    void writeChannel(BitWriter& bw, const Channel& c, int maxSfb, bool withInfo) const {
        int globalGain = 100;
        for (int b = 0; b < maxSfb; ++b)
            if (c.cb[b]) {
                globalGain = c.sf[b];
                break;
            }
        bw.put(uint32_t(globalGain), 8);
        if (withInfo) writeIcsInfo(bw, maxSfb);
        for (int b = 0; b < maxSfb;) {  // section data
            int e = b;
            while (e < maxSfb && c.cb[e] == c.cb[b]) ++e;
            bw.put(uint32_t(c.cb[b]), 4);
            int len = e - b;
            while (len >= 31) {
                bw.put(31, 5);
                len -= 31;
            }
            bw.put(uint32_t(len), 5);
            b = e;
        }
        int prev = globalGain;
        for (int b = 0; b < maxSfb; ++b) {  // scale factors
            if (!c.cb[b]) continue;
            int d = c.sf[b] - prev;
            bw.put(aac::kScalefactorBook.codes[d + 60], aac::kScalefactorBook.lens[d + 60]);
            prev = c.sf[b];
        }
        bw.put(0, 3);  // pulse, tns, gain control: none
        for (int b = 0; b < maxSfb; ++b)
            if (c.cb[b]) writeBand(bw, c.q + swb[b], swb[b + 1] - swb[b], c.cb[b]);
    }

    std::vector<uint8_t> encodeFrame(const float* in) {
        transform(in);
        decideMs();
        for (int c = 0; c < channels; ++c) analyseBands(ch[c]);

        const double avg = double(bitrate) * 1000.0 * 1024.0 / rate;
        const double cap = 6144.0 * channels;
        const int budget = int(std::min(cap, avg + reservoir * 0.5));
        // Smallest scalefactor shift (finest quantisation) that fits the budget.
        int lo = -100, hi = 200;
        while (lo < hi) {
            int mid = lo + (hi - lo) / 2;  // rounds down even for negative bounds
            if (frameBits(mid) <= budget) hi = mid;
            else lo = mid + 1;
        }
        frameBits(lo);

        BitWriter bw;
        if (channels == 1) {
            bw.put(0, 3);  // SCE
            bw.put(0, 4);
            writeChannel(bw, ch[0], ch[0].maxSfb, true);
        } else {
            int m = std::max(ch[0].maxSfb, ch[1].maxSfb);
            bw.put(1, 3);  // CPE
            bw.put(0, 4);
            bw.put(1, 1);  // common window
            writeIcsInfo(bw, m);
            bool anyUsed = false;
            for (int b = 0; b < m; ++b) anyUsed = anyUsed || ms[b];
            bw.put(anyUsed ? 1 : 0, 2);
            if (anyUsed)
                for (int b = 0; b < m; ++b) bw.putBit(ms[b]);
            writeChannel(bw, ch[0], m, false);
            writeChannel(bw, ch[1], m, false);
        }
        bw.put(7, 3);  // END
        bw.alignToByte();
        reservoir = std::clamp(reservoir + avg - double(bw.bits()), 0.0, cap - avg);
        ++framesOut;
        return bw.data();
    }
};

bool AacEncoder::supportsRate(uint32_t rate) {
    int i = aac::exactSamplingIndex(rate);
    return i >= 3;  // 48 kHz and below
}

AacEncoder::AacEncoder(uint32_t rate, int channels, int bitrateKbps)
    : impl_(std::make_unique<Impl>(rate, channels, bitrateKbps)) {}
AacEncoder::~AacEncoder() = default;

int AacEncoder::bitrateKbps() const { return impl_->bitrate; }
uint64_t AacEncoder::inputFrames() const { return impl_->inputFrames; }

std::vector<uint8_t> AacEncoder::audioSpecificConfig() const {
    uint16_t v = uint16_t((2 << 11) | (impl_->sfIndex << 7) | (impl_->channels << 3));
    return {uint8_t(v >> 8), uint8_t(v)};
}

void AacEncoder::encode(const float* samples, size_t frames, std::vector<std::vector<uint8_t>>& out) {
    Impl& m = *impl_;
    m.inputFrames += frames;
    m.pending.insert(m.pending.end(), samples, samples + frames * size_t(m.channels));
    const size_t frameSamples = 1024 * size_t(m.channels);
    size_t pos = 0;
    while (m.pending.size() - pos >= frameSamples) {
        out.push_back(m.encodeFrame(m.pending.data() + pos));
        pos += frameSamples;
    }
    m.pending.erase(m.pending.begin(), m.pending.begin() + long(pos));
}

void AacEncoder::finish(std::vector<std::vector<uint8_t>>& out) {
    Impl& m = *impl_;
    // Output frame n decodes input samples [1024(n-1), 1024n): keep going until all are covered.
    const uint64_t need = (m.inputFrames + 1023) / 1024 + 1;
    const size_t frameSamples = 1024 * size_t(m.channels);
    while (m.framesOut < need) {
        m.pending.resize(frameSamples, 0.0f);
        out.push_back(m.encodeFrame(m.pending.data()));
        std::fill(m.pending.begin(), m.pending.end(), 0.0f);
    }
    m.pending.clear();
}

}  // namespace ac
