// MPEG-1 Layer III encoder (ISO/IEC 11172-3).
//
// Pipeline per granule (576 samples per channel):
//   polyphase analysis filterbank (32 subbands) -> 18-point MDCT per subband (long blocks)
//   -> alias-reduction butterflies -> optional M/S stereo -> quantisation with a
//   global-gain rate loop -> Huffman coding with optimal table/region selection.
// Frames are CBR; a bit reservoir (main_data_begin) lets granules borrow unused bytes.
#include "encode/mp3/Mp3Encoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>

#include "core/Types.h"
#include "encode/BitWriter.h"
#include "encode/mp3/Mp3Tables.h"

namespace ac {

namespace {

constexpr double kPi = 3.14159265358979323846;
const int kBitrates[15] = {0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320};

const int kSfbLong44[23] = {0, 4, 8, 12, 16, 20, 24, 30, 36, 44, 52, 62, 74, 90, 110, 134, 162, 196, 238, 288, 342, 418, 576};
const int kSfbLong48[23] = {0, 4, 8, 12, 16, 20, 24, 30, 36, 42, 50, 60, 72, 88, 106, 128, 156, 190, 230, 276, 330, 384, 576};
const int kSfbLong32[23] = {0, 4, 8, 12, 16, 20, 24, 30, 36, 44, 54, 66, 82, 102, 126, 156, 194, 240, 296, 364, 448, 550, 576};

// Alias-reduction coefficients (ISO table B.9).
const double kAliasC[8] = {-0.6, -0.535, -0.33, -0.185, -0.095, -0.041, -0.0142, -0.0037};

// Huffman "table candidates": table number, code table and linbits.
struct Cand {
    int number;
    const mp3::PairTable* tab;
    int linbits;
};

struct Granule {
    int partBits = 0, bigValues = 0, globalGain = 210, table[3] = {0, 0, 0}, region0 = 0, region1 = 0, count1Table = 0;
    int count1End = 0;
    int ix[576];
    bool sign[576];
};

}  // namespace

struct Mp3Encoder::Impl {
    uint32_t rate;
    int channels;
    int bitrate;
    int bitrateIndex = 0;
    int sfIndexBits = 0;  // header sampling_frequency field
    const int* sfb = kSfbLong44;
    int sideBytes;

    // analysis state
    double fifo[2][512] = {};
    double prevSub[2][32][18] = {};
    double cosTable[32][64];
    double mdctCos[18][36];
    double mdctWin[36];
    double cs[8], ca[8];
    std::vector<float> pending;  // interleaved input not yet encoded

    // frame / reservoir state
    long fracAcc = 0;
    int resvBytes = 0;
    std::vector<uint8_t> slots;  // main-data slots of frames not yet written
    struct Pending {
        std::vector<uint8_t> headerSide;
        size_t slotOffset, slotLen;
    };
    std::deque<Pending> frames;
    uint64_t audioFrames = 0;
    uint64_t inputFrames = 0;  // samples per channel received

    std::vector<Cand> cands;

    Impl(uint32_t r, int ch, int kbps) : rate(r), channels(ch), bitrate(nearestBitrate(kbps)) {
        if (!supportsRate(r)) throw Error("MP3 encoder: unsupported sample rate");
        if (ch < 1 || ch > 2) throw Error("MP3 encoder: only mono or stereo is supported");
        for (int i = 1; i < 15; ++i)
            if (kBitrates[i] == bitrate) bitrateIndex = i;
        sfIndexBits = r == 44100 ? 0 : r == 48000 ? 1 : 2;
        sfb = r == 44100 ? kSfbLong44 : r == 48000 ? kSfbLong48 : kSfbLong32;
        sideBytes = ch == 1 ? 17 : 32;
        for (int k = 0; k < 32; ++k)
            for (int i = 0; i < 64; ++i) cosTable[k][i] = std::cos((2 * k + 1) * (i - 16) * kPi / 64);
        for (int m = 0; m < 18; ++m)
            for (int i = 0; i < 36; ++i) mdctCos[m][i] = std::cos(kPi / 72 * (2 * i + 1 + 18) * (2 * m + 1));
        for (int i = 0; i < 36; ++i) mdctWin[i] = std::sin(kPi / 36 * (i + 0.5));
        for (int i = 0; i < 8; ++i) {
            double s = std::sqrt(1 + kAliasC[i] * kAliasC[i]);
            cs[i] = 1 / s;
            ca[i] = kAliasC[i] / s;
        }
        for (int t = 1; t < 16; ++t)
            if (mp3::kPairTables[t].xlen) cands.push_back({t, &mp3::kPairTables[t], 0});
        const int lin16[8] = {1, 2, 3, 4, 6, 8, 10, 13}, lin24[8] = {4, 5, 6, 7, 8, 9, 11, 13};
        for (int i = 0; i < 8; ++i) cands.push_back({16 + i, &mp3::kTable16, lin16[i]});
        for (int i = 0; i < 8; ++i) cands.push_back({24 + i, &mp3::kTable24, lin24[i]});
    }

    int frameBytes(bool& padding) {
        long num = 144000L * bitrate;  // 144 * bitrate(bps) / rate
        int bytes = int(num / long(rate));
        long rem = num % long(rate);
        fracAcc += rem;
        padding = false;
        if (fracAcc >= long(rate)) {
            fracAcc -= long(rate);
            padding = true;
            ++bytes;
        }
        return bytes;
    }

    // ---------- analysis ----------
    // Consumes 576 samples of channel `ch` from `in` (stride = channels) and produces xr[576].
    void analyse(const float* in, int ch, double* xr) {
        double sub[18][32];
        for (int t = 0; t < 18; ++t) {
            double* x = fifo[ch];
            std::memmove(x + 32, x, sizeof(double) * 480);
            for (int i = 31; i >= 0; --i) x[i] = in[size_t((t * 32 + (31 - i)) * channels + ch)];
            double y[64];
            for (int i = 0; i < 64; ++i) {
                double s = 0;
                for (int j = 0; j < 8; ++j) s += mp3::kAnalysisWindow[i + 64 * j] * x[i + 64 * j];
                y[i] = s;
            }
            for (int k = 0; k < 32; ++k) {
                double s = 0;
                for (int i = 0; i < 64; ++i) s += cosTable[k][i] * y[i];
                // frequency inversion: odd subbands, odd time slots
                sub[t][k] = ((k & 1) && (t & 1)) ? -s : s;
            }
        }
        for (int k = 0; k < 32; ++k) {
            double z[36];
            for (int i = 0; i < 18; ++i) {
                z[i] = prevSub[ch][k][i] * mdctWin[i];
                z[18 + i] = sub[i][k] * mdctWin[18 + i];
                prevSub[ch][k][i] = sub[i][k];
            }
            for (int m = 0; m < 18; ++m) {
                double s = 0;
                for (int i = 0; i < 36; ++i) s += z[i] * mdctCos[m][i];
                xr[k * 18 + m] = s * kMdctScale;
            }
        }
        // alias reduction (encoder side: inverse of the decoder butterflies)
        for (int k = 1; k < 32; ++k)
            for (int i = 0; i < 8; ++i) {
                double a = xr[18 * k - 1 - i], b = xr[18 * k + i];
                xr[18 * k - 1 - i] = a * cs[i] + b * ca[i];
                xr[18 * k + i] = b * cs[i] - a * ca[i];
            }
    }

    static constexpr double kMdctScale = 1.0 / 9.0;  // calibrated: unity gain through minimp3/FFmpeg

    double cutoffHz() const {
        int perChannel = channels == 2 ? bitrate / 2 : int(bitrate / 1.4);
        double hz = perChannel >= 128 ? 20000 : perChannel >= 96 ? 19000 : perChannel >= 80 ? 17500
                  : perChannel >= 64 ? 16000 : perChannel >= 48 ? 14000 : perChannel >= 32 ? 11000 : 8000;
        return std::min(hz, rate / 2.0);
    }

    // ---------- quantisation & bit counting ----------
    void quantize(const double* xr, int gg, Granule& g) {
        double step = std::pow(2.0, -(gg - 210) / 4.0);
        for (int i = 0; i < 576; ++i) {
            double a = std::fabs(xr[i]) * step;
            double sa = std::sqrt(a);  // a^0.75 = sqrt(a) * sqrt(sqrt(a)), much faster than pow()
            double r = sa * std::sqrt(sa) + 0.4054;
            g.ix[i] = r >= 1e6 ? 1000000 : int(r);  // values > 8206 are rejected by the rate loop
            g.sign[i] = xr[i] < 0;
        }
    }

    // Bits for pairs [lo, hi) with candidate c (large if values don't fit).
    int64_t pairBits(const Granule& g, int lo, int hi, const Cand& c) const {
        int64_t bits = 0;
        const int xlen = c.tab->xlen;
        const int maxv = c.linbits ? 15 + (1 << c.linbits) - 1 : xlen - 1;
        for (int i = lo; i < hi; i += 2) {
            int x = g.ix[i], y = g.ix[i + 1];
            if (x > maxv || y > maxv) return int64_t(1) << 40;
            int xx = std::min(x, 15), yy = std::min(y, 15);
            if (!c.linbits && (x >= xlen || y >= xlen)) return int64_t(1) << 40;
            bits += c.tab->lens[xx * xlen + yy] + (x != 0) + (y != 0);
            if (c.linbits) bits += (xx == 15 ? c.linbits : 0) + (yy == 15 ? c.linbits : 0);
        }
        return bits;
    }

    // Cumulative bits per candidate table over the value pairs (computed once per quantisation),
    // so any region's cost is a subtraction. Pairs a table can't code count as "huge".
    static constexpr int64_t kHuge = int64_t(1) << 32;
    std::vector<int64_t> prefix;  // cands.size() x 289

    void buildPrefix(const Granule& g, int bigEnd) {
        const size_t pairs = size_t(bigEnd / 2);
        prefix.assign(cands.size() * 289, 0);
        for (size_t ci = 0; ci < cands.size(); ++ci) {
            const Cand& c = cands[ci];
            const int xlen = c.tab->xlen;
            const int maxv = c.linbits ? 15 + (1 << c.linbits) - 1 : xlen - 1;
            int64_t* p = &prefix[ci * 289];
            for (size_t k = 0; k < pairs; ++k) {
                int x = g.ix[2 * k], y = g.ix[2 * k + 1];
                int64_t bits;
                if (x > maxv || y > maxv) {
                    bits = kHuge;
                } else {
                    int xx = std::min(x, 15), yy = std::min(y, 15);
                    bits = c.tab->lens[xx * xlen + yy] + (x != 0) + (y != 0);
                    if (c.linbits) bits += (xx == 15 ? c.linbits : 0) + (yy == 15 ? c.linbits : 0);
                }
                p[k + 1] = p[k] + bits;
            }
        }
    }

    // Cheapest table for pairs [lo, hi) (uses the prefix sums from buildPrefix).
    int64_t bestTable(const Granule& g, int lo, int hi, int& table) const {
        table = 0;
        if (hi <= lo) return 0;
        bool any = false;
        for (int i = lo; i < hi && !any; ++i) any = g.ix[i] != 0;
        if (!any) return 0;
        int64_t best = int64_t(1) << 62;
        for (size_t ci = 0; ci < cands.size(); ++ci) {
            const int64_t* p = &prefix[ci * 289];
            int64_t b = p[hi / 2] - p[lo / 2];
            if (b < best) {
                best = b;
                table = cands[ci].number;
            }
        }
        return best;
    }

    // Finds regions/tables and returns the total Huffman bits for the quantised granule.
    int64_t countBits(Granule& g) {
        int i = 576;
        while (i >= 2 && g.ix[i - 1] == 0 && g.ix[i - 2] == 0) i -= 2;
        g.count1End = i;
        while (i >= 4 && g.ix[i - 1] <= 1 && g.ix[i - 2] <= 1 && g.ix[i - 3] <= 1 && g.ix[i - 4] <= 1) i -= 4;
        const int bigEnd = i;
        g.bigValues = bigEnd / 2;

        // count1 region
        int64_t bitsA = 0, bitsB = 0;
        for (int q = bigEnd; q < g.count1End; q += 4) {
            int idx = g.ix[q] * 8 + g.ix[q + 1] * 4 + g.ix[q + 2] * 2 + g.ix[q + 3];
            int nz = g.ix[q] + g.ix[q + 1] + g.ix[q + 2] + g.ix[q + 3];
            bitsA += mp3::kQuadLensA[idx] + nz;
            bitsB += 4 + nz;
        }
        g.count1Table = bitsB < bitsA ? 1 : 0;
        int64_t count1Bits = std::min(bitsA, bitsB);

        // big-values: search region boundaries (at scalefactor band edges)
        buildPrefix(g, bigEnd);
        int64_t best = int64_t(1) << 62;
        if (bigEnd == 0) {
            g.region0 = g.region1 = 0;
            g.table[0] = g.table[1] = g.table[2] = 0;
            best = 0;
        } else {
            for (int r0 = 0; r0 < 16; ++r0) {
                int a = std::min(sfb[r0 + 1], bigEnd);
                int t0 = 0;
                int64_t b0 = bestTable(g, 0, a, t0);
                if (b0 >= best) continue;
                for (int r1 = 0; r1 < 8 && r0 + r1 + 2 <= 22; ++r1) {
                    int b = std::min(sfb[r0 + r1 + 2], bigEnd);
                    int t1 = 0, t2 = 0;
                    int64_t b1 = bestTable(g, a, b, t1);
                    if (b0 + b1 >= best) continue;
                    int64_t b2 = bestTable(g, b, bigEnd, t2);
                    if (b0 + b1 + b2 < best) {
                        best = b0 + b1 + b2;
                        g.region0 = r0;
                        g.region1 = r1;
                        g.table[0] = t0;
                        g.table[1] = t1;
                        g.table[2] = t2;
                    }
                    if (b >= bigEnd) break;
                }
                if (a >= bigEnd) break;
            }
        }
        g.partBits = int(best + count1Bits);
        return g.partBits;
    }

    // Rate loop: the finest global gain whose bits fit the budget.
    void quantizeToBudget(const double* xr, int budget, Granule& g) {
        double maxAbs = 0;
        for (int i = 0; i < 576; ++i) maxAbs = std::max(maxAbs, std::fabs(xr[i]));
        if (maxAbs < 1e-12) {
            std::memset(g.ix, 0, sizeof g.ix);
            std::memset(g.sign, 0, sizeof g.sign);
            g.globalGain = 210;
            countBits(g);
            return;
        }
        // smallest gain keeping every value <= 8206 (largest codable)
        int lo = std::max(0, int(std::ceil(210 + 4 * std::log2(maxAbs / std::pow(8206.0 - 0.4054, 4.0 / 3.0)))));
        int hi = 255;
        lo = std::min(lo, hi);
        // binary search for the smallest gain with bits <= budget
        while (lo < hi) {
            int mid = lo + (hi - lo) / 2;
            quantize(xr, mid, g);
            if (countBits(g) <= budget) hi = mid;
            else lo = mid + 1;
        }
        quantize(xr, lo, g);
        countBits(g);
        g.globalGain = lo;
    }

    // ---------- bitstream ----------
    void writeGranule(BitWriter& bw, const Granule& g) {
        const int bigEnd = g.bigValues * 2;
        int a = std::min(sfb[g.region0 + 1], bigEnd);
        int b = std::min(sfb[g.region0 + g.region1 + 2], bigEnd);
        int bounds[4] = {0, a, b, bigEnd};
        for (int r = 0; r < 3; ++r) {
            int t = g.table[r];
            if (t == 0) continue;
            const mp3::PairTable* tab = t < 16 ? &mp3::kPairTables[t] : t < 24 ? &mp3::kTable16 : &mp3::kTable24;
            int linbits = 0;
            for (const Cand& c : cands)
                if (c.number == t) linbits = c.linbits;
            for (int i = bounds[r]; i < bounds[r + 1]; i += 2) {
                int x = g.ix[i], y = g.ix[i + 1];
                int xx = std::min(x, 15), yy = std::min(y, 15);
                int idx = xx * tab->xlen + yy;
                bw.put(tab->codes[idx], tab->lens[idx]);
                if (linbits && xx == 15) bw.put(uint32_t(x - 15), linbits);
                if (x) bw.putBit(g.sign[i]);
                if (linbits && yy == 15) bw.put(uint32_t(y - 15), linbits);
                if (y) bw.putBit(g.sign[i + 1]);
            }
        }
        for (int q = bigEnd; q < g.count1End; q += 4) {
            int idx = g.ix[q] * 8 + g.ix[q + 1] * 4 + g.ix[q + 2] * 2 + g.ix[q + 3];
            if (g.count1Table == 0) bw.put(mp3::kQuadCodesA[idx], mp3::kQuadLensA[idx]);
            else bw.put(uint32_t(15 - idx), 4);
            for (int k = 0; k < 4; ++k)
                if (g.ix[q + k]) bw.putBit(g.sign[q + k]);
        }
    }

    void writeHeader(BitWriter& bw, bool padding, bool ms) const {
        bw.put(0xFFF, 12);
        bw.put(1, 1);  // MPEG-1
        bw.put(1, 2);  // Layer III
        bw.put(1, 1);  // no CRC
        bw.put(uint32_t(bitrateIndex), 4);
        bw.put(uint32_t(sfIndexBits), 2);
        bw.put(padding ? 1 : 0, 1);
        bw.put(0, 1);                                      // private
        bw.put(channels == 1 ? 3 : (ms ? 1 : 0), 2);      // mono / joint stereo / stereo
        bw.put(ms ? 2 : 0, 2);                             // mode extension: M/S on
        bw.put(0, 1);                                      // copyright
        bw.put(1, 1);                                      // original
        bw.put(0, 2);                                      // emphasis
    }

    void encodeFrame(const float* in, std::vector<uint8_t>& out) {
        bool padding;
        const int fbytes = frameBytes(padding);
        const int slotLen = fbytes - 4 - sideBytes;

        // MDCT coefficients for both granules
        static thread_local double xr[2][2][576];
        for (int gr = 0; gr < 2; ++gr)
            for (int ch = 0; ch < channels; ++ch) analyse(in + size_t(gr * 576 * channels), ch, xr[gr][ch]);

        // Band limit (like other encoders): spend bits on audible frequencies first.
        const int cutoffBin = std::min(576, int(cutoffHz() * 2.0 * 576 / rate));
        for (int gr = 0; gr < 2; ++gr)
            for (int ch = 0; ch < channels; ++ch)
                for (int i = cutoffBin; i < 576; ++i) xr[gr][ch][i] = 0;

        // Joint stereo decision for the frame: M/S when it lowers the energy product.
        bool ms = false;
        if (channels == 2) {
            double el = 0, er = 0, em = 0, es = 0;
            for (int gr = 0; gr < 2; ++gr)
                for (int i = 0; i < 576; ++i) {
                    double l = xr[gr][0][i], r = xr[gr][1][i];
                    el += l * l;
                    er += r * r;
                    em += (l + r) * (l + r) * 0.5;
                    es += (l - r) * (l - r) * 0.5;
                }
            ms = em * es < 0.7 * el * er;
            if (ms)
                for (int gr = 0; gr < 2; ++gr)
                    for (int i = 0; i < 576; ++i) {
                        double l = xr[gr][0][i], r = xr[gr][1][i];
                        xr[gr][0][i] = (l + r) * 0.70710678118654752;
                        xr[gr][1][i] = (l - r) * 0.70710678118654752;
                    }
        }

        // Bit budget: this frame's slot plus the reservoir; split evenly with carry-over.
        const int available = (resvBytes + slotLen) * 8;
        const int mean = slotLen * 8;
        int remaining = std::min(available, mean + resvBytes * 8 / 2);
        static thread_local Granule g[2][2];
        int used = 0;
        const int parts = 2 * channels;
        int done = 0;
        for (int gr = 0; gr < 2; ++gr)
            for (int ch = 0; ch < channels; ++ch) {
                int budget = (remaining - used) / (parts - done);
                budget = std::min(budget, 4095);
                quantizeToBudget(xr[gr][ch], budget, g[gr][ch]);
                used += g[gr][ch].partBits;
                ++done;
            }

        BitWriter md;
        for (int gr = 0; gr < 2; ++gr)
            for (int ch = 0; ch < channels; ++ch) writeGranule(md, g[gr][ch]);
        md.alignToByte();
        const int mdBytes = int(md.bytes());

        // header + side info
        BitWriter hs;
        writeHeader(hs, padding, ms);
        hs.put(uint32_t(resvBytes), 9);
        hs.put(0, channels == 1 ? 5 : 3);  // private bits
        for (int ch = 0; ch < channels; ++ch) hs.put(0, 4);  // scfsi
        for (int gr = 0; gr < 2; ++gr)
            for (int ch = 0; ch < channels; ++ch) {
                const Granule& q = g[gr][ch];
                hs.put(uint32_t(q.partBits), 12);
                hs.put(uint32_t(q.bigValues), 9);
                hs.put(uint32_t(q.globalGain), 8);
                hs.put(0, 4);  // scalefac_compress
                hs.put(0, 1);  // window switching
                for (int r = 0; r < 3; ++r) hs.put(uint32_t(q.table[r]), 5);
                hs.put(uint32_t(q.region0), 4);
                hs.put(uint32_t(q.region1), 3);
                hs.put(0, 1);  // preflag
                hs.put(0, 1);  // scalefac_scale
                hs.put(uint32_t(q.count1Table), 1);
            }

        // Place main data: it starts resvBytes before this frame's slot.
        size_t slotOffset = slots.size();
        slots.resize(slots.size() + size_t(slotLen), 0);
        size_t start = slotOffset - size_t(resvBytes);
        std::memcpy(slots.data() + start, md.data().data(), size_t(mdBytes));
        frames.push_back({hs.data(), slotOffset, size_t(slotLen)});
        ++audioFrames;

        resvBytes = std::min(511, resvBytes + slotLen - mdBytes);
        flushFrames(out, slots.size() - size_t(resvBytes));
    }

    // Writes out frames whose slots can no longer receive data (everything before `limit`).
    void flushFrames(std::vector<uint8_t>& out, size_t limit) {
        size_t consumed = 0;
        while (!frames.empty() && frames.front().slotOffset + frames.front().slotLen <= limit) {
            const Pending& f = frames.front();
            out.insert(out.end(), f.headerSide.begin(), f.headerSide.end());
            out.insert(out.end(), slots.begin() + long(f.slotOffset), slots.begin() + long(f.slotOffset + f.slotLen));
            consumed = f.slotOffset + f.slotLen;
            frames.pop_front();
        }
        if (consumed) {
            slots.erase(slots.begin(), slots.begin() + long(consumed));
            for (auto& f : frames) f.slotOffset -= consumed;
        }
    }
};

int Mp3Encoder::nearestBitrate(int kbps) {
    int best = 128;
    for (int i = 1; i < 15; ++i)
        if (std::abs(kBitrates[i] - kbps) < std::abs(best - kbps)) best = kBitrates[i];
    return best;
}

Mp3Encoder::Mp3Encoder(uint32_t rate, int channels, int bitrateKbps)
    : impl_(std::make_unique<Impl>(rate, channels, bitrateKbps)) {}
Mp3Encoder::~Mp3Encoder() = default;

void Mp3Encoder::encode(const float* samples, size_t frames, std::vector<uint8_t>& out) {
    Impl& m = *impl_;
    m.inputFrames += frames;
    m.pending.insert(m.pending.end(), samples, samples + frames * size_t(m.channels));
    const size_t frameSamples = 1152 * size_t(m.channels);
    size_t pos = 0;
    while (m.pending.size() - pos >= frameSamples) {
        m.encodeFrame(m.pending.data() + pos, out);
        pos += frameSamples;
    }
    m.pending.erase(m.pending.begin(), m.pending.begin() + long(pos));
}

void Mp3Encoder::finish(std::vector<uint8_t>& out) {
    Impl& m = *impl_;
    // Encode zero-padded frames until the decoder's output (which lags the input by
    // kEncoderDelay + 529 samples) covers every input sample.
    const uint64_t need = (m.inputFrames + kEncoderDelay + 529 + 1151) / 1152;
    const size_t frameSamples = 1152 * size_t(m.channels);
    while (m.audioFrames < need) {
        m.pending.resize(frameSamples, 0.0f);
        m.encodeFrame(m.pending.data(), out);
        std::fill(m.pending.begin(), m.pending.end(), 0.0f);
    }
    m.pending.clear();
    m.flushFrames(out, m.slots.size());
}

uint64_t Mp3Encoder::audioFrames() const { return impl_->audioFrames; }

size_t Mp3Encoder::infoFrameSize() const { return size_t(144000L * impl_->bitrate / long(impl_->rate)); }

std::vector<uint8_t> Mp3Encoder::infoFrame(uint64_t totalBytes) const {
    const Impl& m = *impl_;
    std::vector<uint8_t> f(infoFrameSize(), 0);
    BitWriter hs;
    m.writeHeader(hs, false, false);
    std::memcpy(f.data(), hs.data().data(), 4);
    size_t p = 4 + size_t(m.sideBytes);
    auto be32 = [&](uint32_t v) {
        for (int i = 3; i >= 0; --i) f[p++] = uint8_t(v >> (8 * i));
    };
    std::memcpy(&f[p], "Info", 4);
    p += 4;
    be32(0x0F);  // frames, bytes, TOC, quality present
    be32(uint32_t(m.audioFrames));
    be32(uint32_t(totalBytes));
    for (int i = 0; i < 100; ++i) f[p++] = uint8_t(i * 256 / 100);  // CBR: linear TOC
    be32(0);                                                          // quality
    // Gapless extension (LAME-tag layout): encoder string, ..., delay/padding at offset 21.
    size_t tag = p;
    std::memcpy(&f[p], "AudCnv0.3", 9);
    f[tag + 9] = 0x00;
    f[tag + 10] = uint8_t(std::min(255, int(m.rate / 2 / 100)));  // lowpass / 100 Hz
    f[tag + 20] = uint8_t(std::min(255, m.bitrate));
    // Encoder delay and end padding (12 bits each): decoders trim delay + 529 samples at the
    // start and stop after exactly the input length.
    int64_t padding = int64_t(m.audioFrames) * 1152 - kEncoderDelay - int64_t(m.inputFrames);
    padding = std::clamp<int64_t>(padding, 0, 4095);
    f[tag + 21] = uint8_t(kEncoderDelay >> 4);
    f[tag + 22] = uint8_t(((kEncoderDelay & 15) << 4) | int(padding >> 8));
    f[tag + 23] = uint8_t(padding & 0xFF);
    // music length (bytes after this frame)
    uint32_t music = uint32_t(totalBytes - f.size());
    for (int i = 0; i < 4; ++i) f[tag + 28 + size_t(i)] = uint8_t(music >> (24 - 8 * i));
    return f;
}

}  // namespace ac
