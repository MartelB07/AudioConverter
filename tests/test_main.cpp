// Self-contained test runner (no test framework needed).
//   audioconv_tests                         run all tests
//   audioconv_tests --make-samples <dir>    write the synthetic sample files for manual testing
//   audioconv_tests --compare <media> <wav> decode <media> and compare it with a reference decode
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "SampleFiles.h"
#include "app/Converter.h"
#include "core/BitReader.h"
#include "core/Types.h"
#include "decode/Decoder.h"
#include "decode/Vlc.h"
#include "decode/XiphLacing.h"
#include "decode/aac/AacHuffmanTables.h"
#include "demux/Demuxer.h"
#include "dsp/ChannelMix.h"
#include "dsp/Mdct.h"
#include "dsp/Resampler.h"

namespace fs = std::filesystem;
using namespace ac;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::fprintf(stderr, "    FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)

fs::path g_dir;

// Decodes the first audio track of a file into one buffer.
AudioBuffer decodeAll(const fs::path& p) {
    auto d = openDemuxer(p);
    int idx = -1;
    for (auto& s : d->streams())
        if (s.type == StreamType::Audio) {
            idx = s.index;
            break;
        }
    if (idx < 0) throw Error("no audio");
    auto dec = createDecoder(d->streams()[size_t(idx)]);
    d->selectStream(idx);
    AudioBuffer all, b;
    Packet pkt;
    while (d->readPacket(pkt)) {
        dec->decode(pkt, b);
        all.sampleRate = b.sampleRate;
        all.channels = b.channels;
        all.samples.insert(all.samples.end(), b.samples.begin(), b.samples.end());
    }
    return all;
}

// Returns the largest absolute difference, or infinity if the shapes differ.
double maxDiff(const AudioBuffer& a, const samples::Expected& e) {
    if (a.sampleRate != e.sampleRate || a.channels != e.channels || a.samples.size() != e.samples.size()) {
        std::fprintf(stderr, "    shape mismatch: got %u Hz %u ch %zu samples, expected %u Hz %u ch %zu samples\n",
                     a.sampleRate, a.channels, a.samples.size(), e.sampleRate, e.channels, e.samples.size());
        return INFINITY;
    }
    double m = 0;
    for (size_t i = 0; i < a.samples.size(); ++i) m = std::max(m, double(std::fabs(a.samples[i] - e.samples[i])));
    return m;
}

// Writes the sample, checks direct decoding, then converts to WAV and checks the WAV too.
void roundTrip(const std::string& name, const samples::Bytes& bytes, const samples::Expected& e, int wavBits,
               double tolerance) {
    fs::path in = g_dir / name;
    samples::writeFile(in, bytes);

    CHECK(maxDiff(decodeAll(in), e) == 0.0);

    fs::path out = g_dir / (name + ".wav");
    ConvertOptions opt;
    opt.wavBits = wavBits;
    double lastProgress = 0;
    ConvertResult r = convertFile(in, out, opt, [&](double p) { lastProgress = p; });
    CHECK(r.frames == e.samples.size() / e.channels);
    CHECK(!r.truncated);
    CHECK(lastProgress == 1.0);
    CHECK(!fs::exists(fs::path(out).concat(".partial")));
    CHECK(maxDiff(decodeAll(out), e) <= tolerance);
}

void testBitReader() {
    const uint8_t d[] = {0xA5, 0x0F, 0xF0};
    BitReader br(d, sizeof d);
    CHECK(br.read(1) == 1);
    CHECK(br.read(3) == 2);
    CHECK(br.read(4) == 5);
    CHECK(br.read(12) == 0x0FF);
    CHECK(br.bitsLeft() == 4);
    bool threw = false;
    try {
        br.read(5);
    } catch (const Error&) {
        threw = true;
    }
    CHECK(threw);
}

void testG711() {
    CHECK(alawToLinear(0xD5) == 8);
    CHECK(alawToLinear(0x55) == -8);
    CHECK(alawToLinear(0xAA) == 32256);
    CHECK(alawToLinear(0x2A) == -32256);
    CHECK(mulawToLinear(0xFF) == 0);
    CHECK(mulawToLinear(0x80) == 32124);
    CHECK(mulawToLinear(0x00) == -32124);
}

void testChannelMix() {
    AudioBuffer in;
    in.sampleRate = 48000;
    in.channels = 6;
    in.samples = {1, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1, -1, 1, 0, 0, 0, 0, 0};
    AudioBuffer out;
    remixChannels(in, 2, out);
    CHECK(out.channels == 2 && out.frames() == 3);
    for (float s : out.samples) CHECK(s <= 1.0001f && s >= -1.0001f);
    CHECK(out.samples[0] > 0.99f && out.samples[1] > 0.99f);  // full-scale everywhere stays full-scale
    CHECK(out.samples[4] > 0.0f && out.samples[5] == 0.0f);   // left-only stays on the left

    in.channels = 1;
    in.samples = {0.5f, -0.25f};
    remixChannels(in, 2, out);
    CHECK(out.samples == std::vector<float>({0.5f, 0.5f, -0.25f, -0.25f}));
    AudioBuffer mono;
    remixChannels(out, 1, mono);
    CHECK(mono.samples == std::vector<float>({0.5f, -0.25f}));
}

void testWav() {
    samples::Expected e;
    auto b = samples::wav16(44100, 2, 10000, e);
    roundTrip("plain16.wav", b, e, 16, 0.0);
}

void testWavExtensibleAndDownmix() {
    samples::Expected e;
    auto b = samples::wav24Extensible6ch(48000, 4000, e);
    roundTrip("surround24.wav", b, e, 24, 0.0);

    fs::path in = g_dir / "surround24.wav", out = g_dir / "surround24_stereo.wav";
    ConvertOptions opt;
    opt.channels = 2;
    ConvertResult r = convertFile(in, out, opt);
    CHECK(r.channels == 2 && r.frames == 4000);
    AudioBuffer a = decodeAll(out);
    CHECK(a.channels == 2 && a.frames() == 4000);
}

void testAvi() {
    samples::Expected e;
    auto b = samples::aviU8WithVideo(e);
    fs::path p = g_dir / "video.avi";
    samples::writeFile(p, b);
    auto d = openDemuxer(p);
    CHECK(std::string(d->formatName()) == "AVI");
    CHECK(d->streams().size() == 2);
    CHECK(d->streams()[0].type == StreamType::Video);
    CHECK(d->streams()[1].type == StreamType::Audio && d->streams()[1].codec == CodecId::PcmU8);
    roundTrip("video.avi", b, e, 16, 0.0);  // 8-bit values are exact in 16-bit
}

void testMovSowt() {
    samples::Expected e;
    auto b = samples::movSowt16WithVideo(e);
    fs::path p = g_dir / "sowt.mov";
    samples::writeFile(p, b);
    auto d = openDemuxer(p);
    CHECK(std::string(d->formatName()) == "QuickTime MOV");
    CHECK(d->streams().size() == 2);
    CHECK(d->streams()[1].language == "eng");
    CHECK(std::fabs(d->streams()[1].duration - 0.5) < 1e-9);
    roundTrip("sowt.mov", b, e, 16, 0.0);
}

void testMovIn24() {
    samples::Expected e;
    auto b = samples::movIn24LittleEndian(e);
    roundTrip("in24.mov", b, e, 24, 0.0);
}

void testMovLpcmFloat() {
    samples::Expected e;
    auto b = samples::movLpcmFloat32BE(e);
    roundTrip("lpcm.mov", b, e, 32, 0.0);
}

void testMp4Ulaw() {
    samples::Expected e;
    auto b = samples::mp4Ulaw(e);
    roundTrip("ulaw.mp4", b, e, 16, 0.0);
}

void testUnsupportedAndBroken() {
    // AAC track whose frames are garbage: header parsing works, decoding fails cleanly.
    fs::path aac = g_dir / "aac.mp4";
    samples::writeFile(aac, samples::mp4AacGarbage());
    std::string info = describeFile(aac);
    CHECK(info.find("AAC") != std::string::npos);
    CHECK(info.find("not supported") == std::string::npos);
    auto d = openDemuxer(aac);
    CHECK(d->streams()[1].codecPrivate == std::vector<uint8_t>({0x12, 0x10}));
    CHECK(d->streams()[1].bitrate == 128000);
    d.reset();
    fs::path out = g_dir / "aac.wav";
    bool failedCleanly = false;
    try {
        convertFile(aac, out, ConvertOptions{});
    } catch (const Error&) {
        failedCleanly = true;
    }
    CHECK(failedCleanly);
    CHECK(!fs::exists(out));
    CHECK(!fs::exists(fs::path(out).concat(".partial")));

    // A codec that is not supported.
    fs::path ac3 = g_dir / "dts.mp4";
    samples::writeFile(ac3, samples::mp4Dts());
    CHECK(describeFile(ac3).find("not supported") != std::string::npos);
    bool unsupported = false;
    try {
        convertFile(ac3, g_dir / "dts.wav", ConvertOptions{});
    } catch (const UnsupportedError& ex) {
        unsupported = std::string(ex.what()).find("DTS") != std::string::npos;
    }
    CHECK(unsupported);

    // A container planned for a later phase.
    fs::path mpg = g_dir / "fake.mpg";
    samples::writeFile(mpg, {0x00, 0x00, 0x01, 0xBA, 0x44, 0, 4, 0, 4, 1, 1, 0x89, 0xC3, 0xF8});
    bool mpgUnsupported = false;
    try {
        openDemuxer(mpg);
    } catch (const UnsupportedError&) {
        mpgUnsupported = true;
    }
    CHECK(mpgUnsupported);

    fs::path broken = g_dir / "nomoov.mp4";
    samples::writeFile(broken, samples::mp4WithoutMoov());
    bool threw = false;
    try {
        openDemuxer(broken);
    } catch (const Error& ex) {
        threw = std::string(ex.what()).find("moov") != std::string::npos;
    }
    CHECK(threw);

    fs::path mkv = g_dir / "fake.mkv";
    samples::writeFile(mkv, {0x1A, 0x45, 0xDF, 0xA3, 0, 0, 0, 0});
    bool mkvBroken = false;
    try {
        openDemuxer(mkv);
    } catch (const Error&) {
        mkvBroken = true;
    }
    CHECK(mkvBroken);

    // MP3 only allows 32/44.1/48 kHz when the user asks for a rate explicitly.
    bool rateRejected = false;
    ConvertOptions mp3;
    mp3.format = OutputFormat::Mp3;
    mp3.sampleRate = 22050;
    try {
        validateOptions(mp3);
    } catch (const Error&) {
        rateRejected = true;
    }
    CHECK(rateRejected);
}

void testTruncated() {
    samples::Expected e;
    auto b = samples::wav16(8000, 1, 8000, e);
    b.resize(b.size() - 1001);  // cut mid-sample, like an interrupted download
    fs::path in = g_dir / "cut.wav", out = g_dir / "cut_out.wav";
    samples::writeFile(in, b);
    ConvertResult r = convertFile(in, out, ConvertOptions{});
    CHECK(r.truncated);
    CHECK(r.frames == 8000 - 501);
}

// ---- comparing our decode with a reference decode ----
struct Comparison {
    size_t framesOurs = 0, framesRef = 0;
    long lag = 0;                    // ours[i + lag] lines up with ref[i]
    double snr = 0;                  // dB over all channels
    std::vector<double> channelSnr;  // dB per channel (exposes swapped channels)
    uint32_t rateOurs = 0, rateRef = 0;
    int chOurs = 0, chRef = 0;
};

double snrDb(double sig, double err) { return err <= 0 ? 200.0 : 10.0 * std::log10(std::max(sig, 1e-30) / err); }

Comparison compareAudio(const AudioBuffer& ours, const AudioBuffer& ref, long maxLag = 4096) {
    Comparison c;
    c.framesOurs = ours.frames();
    c.framesRef = ref.frames();
    c.rateOurs = ours.sampleRate;
    c.rateRef = ref.sampleRate;
    c.chOurs = ours.channels;
    c.chRef = ref.channels;
    if (ours.channels != ref.channels || !ours.channels) return c;
    const int ch = ref.channels;
    // Find the lag with the best correlation on a window of the first channel.
    const size_t win = std::min<size_t>(16384, std::min(c.framesOurs, c.framesRef));
    const size_t startRef = std::min<size_t>(size_t(maxLag), c.framesRef / 4);
    double best = -1e300;
    for (long lag = -maxLag; lag <= maxLag; ++lag) {
        double dot = 0;
        for (size_t i = startRef; i < startRef + win && i < c.framesRef; ++i) {
            long j = long(i) + lag;
            if (j < 0 || size_t(j) >= c.framesOurs) continue;
            dot += double(ours.samples[size_t(j) * size_t(ch)]) * ref.samples[i * size_t(ch)];
        }
        if (dot > best) {
            best = dot;
            c.lag = lag;
        }
    }
    // Periodic signals correlate at many lags, so also try lag 0 and keep whichever fits better.
    auto measure = [&](long lag, Comparison& out) {
        double sig = 0, err = 0;
        std::vector<double> cs(size_t(ch), 0), ce(size_t(ch), 0);
        for (size_t i = 0; i < c.framesRef; ++i) {
            long j = long(i) + lag;
            if (j < 0 || size_t(j) >= c.framesOurs) continue;
            for (int k = 0; k < ch; ++k) {
                double r = ref.samples[i * size_t(ch) + size_t(k)], o = ours.samples[size_t(j) * size_t(ch) + size_t(k)];
                cs[size_t(k)] += r * r;
                ce[size_t(k)] += (o - r) * (o - r);
            }
        }
        out.channelSnr.clear();
        for (int k = 0; k < ch; ++k) {
            sig += cs[size_t(k)];
            err += ce[size_t(k)];
            out.channelSnr.push_back(snrDb(cs[size_t(k)], ce[size_t(k)]));
        }
        out.snr = snrDb(sig, err);
        out.lag = lag;
    };
    Comparison atBest = c, atZero = c;
    measure(c.lag, atBest);
    measure(0, atZero);
    return atZero.snr >= atBest.snr - 0.1 ? atZero : atBest;
}

void printComparison(const char* name, const Comparison& c) {
    std::printf("%-34s frames %8zu vs ref %8zu (%+ld)  lag %+5ld  SNR %6.1f dB  [", name, c.framesOurs, c.framesRef,
                long(c.framesOurs) - long(c.framesRef), c.lag, c.snr);
    for (size_t i = 0; i < c.channelSnr.size(); ++i) std::printf("%s%.0f", i ? " " : "", c.channelSnr[i]);
    std::printf("]");
    if (c.rateOurs != c.rateRef || c.chOurs != c.chRef)
        std::printf("  MISMATCH: %u Hz %d ch vs ref %u Hz %d ch", c.rateOurs, c.chOurs, c.rateRef, c.chRef);
    std::printf("\n");
}

// ---- Phase 2 unit tests ----
void testImdct() {
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> dist(-1, 1);
    for (int n : {16, 256, 2048}) {
        std::vector<float> in(static_cast<size_t>(n / 2)), fast(static_cast<size_t>(n)), ref(static_cast<size_t>(n));
        for (float& x : in) x = dist(rng);
        Imdct(n).compute(in.data(), fast.data());
        imdctReference(in.data(), ref.data(), n);
        double maxErr = 0;
        for (int i = 0; i < n; ++i) maxErr = std::max(maxErr, double(std::fabs(fast[size_t(i)] - ref[size_t(i)])));
        CHECK(maxErr < 1e-4);
    }
}

void testVlc() {
    // Encode random symbols with the largest AAC codebook, then decode them back.
    const aac::HuffTable& book = aac::kSpectrumBooks[10];
    Vlc vlc(book.codes, book.lens, book.count);
    std::mt19937 rng(3);
    std::vector<int> symbols(2000);
    std::vector<uint8_t> bits((2000 * 16) / 8 + 16, 0);
    size_t pos = 0;
    for (int& s : symbols) {
        s = int(rng() % uint32_t(book.count));
        for (int b = book.lens[s] - 1; b >= 0; --b, ++pos)
            if ((book.codes[s] >> b) & 1) bits[pos / 8] |= uint8_t(0x80 >> (pos % 8));
    }
    BitReader br(bits.data(), bits.size());
    bool ok = true;
    for (int s : symbols) ok = ok && vlc.decode(br) == s;
    CHECK(ok);
    CHECK(br.position() == pos);
}

void testXiphLacing() {
    std::vector<std::vector<uint8_t>> p = {std::vector<uint8_t>(30, 1), std::vector<uint8_t>(600, 2), std::vector<uint8_t>(5, 3)};
    auto joined = joinXiphLacing(p);
    CHECK(splitXiphLacing(joined) == p);
}

void testMkvLacing() {
    samples::Expected e;
    auto b = samples::mkvPcmLaced(e);
    fs::path p = g_dir / "laced.mkv";
    samples::writeFile(p, b);
    auto d = openDemuxer(p);
    CHECK(d->streams().size() == 2);
    CHECK(d->streams()[0].codec == CodecId::PcmS16LE);
    CHECK(std::fabs(d->duration() - 1.0) < 1e-9);
    d.reset();
    roundTrip("laced.mkv", b, e, 16, 0.0);
}

// ---- real-world files made with FFmpeg (tests/media), compared with FFmpeg's own decode ----
struct MediaCase {
    const char* file;
    double minSnr;  // references are 16-bit, which limits the measurable SNR to ~88 dB
};
const MediaCase kMedia[] = {
    {"aac_lc.mp4", 80},     {"aac_frag.mp4", 80},  {"aac.mkv", 80},      {"aac_adts.ts", 80},
    {"aac.flv", 80},        {"aac_51.mp4", 80},    {"aac_8k_mono.m4a", 80}, {"aac_raw.aac", 80},
    {"mp3_raw.mp3", 80},    {"mp3.mp4", 80},       {"mp2.ts", 78},       {"opus.webm", 80},
    {"opus.opus", 80},      {"vorbis.ogg", 80},    {"theora_vorbis.ogv", 80}, {"flac_raw.flac", 75},
    {"flac_51.mkv", 75},    {"pcm.mkv", 150},
    // AC-3: zero-bit bins are filled with random dither, which differs between decoders
    {"ac3_stereo.mkv", 30}, {"ac3_51_cpl.ac3", 30}, {"ac3_44k.ts", 30},
};

void testRealWorldMedia() {
    fs::path dir = AUDIOCONV_TEST_MEDIA_DIR;
    CHECK(fs::exists(dir / "ref"));
    for (const MediaCase& m : kMedia) {
        fs::path in = dir / m.file, ref = dir / "ref" / (std::string(m.file) + ".wav");
        fs::path out = g_dir / (std::string(m.file) + ".out.wav");
        try {
            ConvertOptions opt;
            opt.wavBits = 32;
            convertFile(in, out, opt);
            Comparison c = compareAudio(decodeAll(out), decodeAll(ref), 0);
            bool ok = c.rateOurs == c.rateRef && c.chOurs == c.chRef && c.framesOurs == c.framesRef && c.snr >= m.minSnr;
            if (!ok) {
                std::fprintf(stderr, "    FAILED ");
                printComparison(m.file, c);
                ++g_failures;
            }
        } catch (const std::exception& ex) {
            std::fprintf(stderr, "    FAILED %s: %s\n", m.file, ex.what());
            ++g_failures;
        }
    }
}

// ---- Phase 3: encoders, resampler, AAC copy ----
void testForwardMdct() {
    std::mt19937 rng(11);
    std::uniform_real_distribution<float> dist(-1, 1);
    for (int n : {16, 256, 2048}) {
        std::vector<float> in(static_cast<size_t>(n)), fast(static_cast<size_t>(n / 2)), ref(static_cast<size_t>(n / 2));
        for (float& x : in) x = dist(rng);
        Mdct(n).compute(in.data(), fast.data());
        mdctReference(in.data(), ref.data(), n);
        double maxErr = 0;
        for (int i = 0; i < n / 2; ++i) maxErr = std::max(maxErr, double(std::fabs(fast[size_t(i)] - ref[size_t(i)])));
        CHECK(maxErr < 1e-3);
    }
}

void testResampler() {
    // 1 kHz sine 44.1 kHz -> 48 kHz, compared with the exact sine at 48 kHz (away from the edges).
    const uint32_t in = 44100, out = 48000;
    AudioBuffer src;
    src.sampleRate = in;
    src.channels = 1;
    for (uint32_t i = 0; i < in; ++i) src.samples.push_back(float(0.5 * std::sin(2 * 3.14159265358979 * 1000.0 * i / in)));
    Resampler rs(in, out, 1);
    AudioBuffer a, all;
    for (size_t pos = 0; pos < src.samples.size(); pos += 4000) {  // feed in uneven blocks
        AudioBuffer blk;
        blk.sampleRate = in;
        blk.channels = 1;
        blk.samples.assign(src.samples.begin() + long(pos), src.samples.begin() + long(std::min(src.samples.size(), pos + 4000)));
        rs.process(blk, a);
        all.samples.insert(all.samples.end(), a.samples.begin(), a.samples.end());
    }
    rs.flush(a);
    all.samples.insert(all.samples.end(), a.samples.begin(), a.samples.end());
    CHECK(all.samples.size() == out);  // exactly one second
    double sig = 0, err = 0;
    for (uint32_t i = 2000; i + 2000 < out && i < all.samples.size(); ++i) {
        double r = 0.5 * std::sin(2 * 3.14159265358979 * 1000.0 * i / out);
        sig += r * r;
        err += (all.samples[i] - r) * (all.samples[i] - r);
    }
    CHECK(snrDb(sig, err) > 90);
}

// Encodes a generated WAV with the full converter, decodes the result and checks it.
void encodeAndCheck(OutputFormat fmt, uint32_t rate, uint16_t ch, int kbps, double minSnr, uint32_t expectRate) {
    samples::Expected e;
    // a quieter signal than wav16's default (codecs dislike the deliberate full-scale spike)
    auto b = samples::wav16(rate, ch, rate * 2, e);
    std::string base = std::string("enc_") + std::to_string(rate) + "_" + std::to_string(ch);
    fs::path in = g_dir / (base + ".wav");
    samples::writeFile(in, b);
    fs::path out = g_dir / (base + (fmt == OutputFormat::Mp3 ? ".mp3" : ".m4a"));
    ConvertOptions opt;
    opt.format = fmt;
    opt.bitrateKbps = kbps;
    ConvertResult r = convertFile(in, out, opt);
    CHECK(r.sampleRate == expectRate);
    CHECK(r.channels == ch);
    AudioBuffer dec = decodeAll(out);  // demuxer + decoder, no gapless trimming applied here
    // decode again through the converter (applies gapless trimming) for the length check
    fs::path back = g_dir / (base + "_back.wav");
    ConvertOptions w;
    w.wavBits = 32;
    ConvertResult rb = convertFile(out, back, w);
    CHECK(rb.sampleRate == expectRate);
    if (expectRate == rate) {
        CHECK(rb.frames == e.samples.size() / ch);  // gapless: exactly the input length
        AudioBuffer ref;
        ref.sampleRate = rate;
        ref.channels = ch;
        ref.samples = e.samples;
        for (size_t i = 7 * ch; i < 8 * size_t(ch); ++i) ref.samples[i] = 0;  // ignore the spike sample
        AudioBuffer ours = decodeAll(back);
        for (size_t i = 7 * ch; i < 8 * size_t(ch); ++i) ours.samples[i] = 0;
        Comparison c = compareAudio(ours, ref, 0);
        if (c.snr < minSnr) printComparison(out.filename().string().c_str(), c);
        CHECK(c.snr >= minSnr);
    }
    (void)dec;
}

void testMp3Encoder() {
    encodeAndCheck(OutputFormat::Mp3, 44100, 2, 192, 20, 44100);
    encodeAndCheck(OutputFormat::Mp3, 48000, 1, 128, 20, 48000);
    encodeAndCheck(OutputFormat::Mp3, 22050, 2, 128, 0, 44100);  // resampled to an MP3 rate
}

void testAacEncoder() {
    encodeAndCheck(OutputFormat::M4a, 44100, 2, 192, 20, 44100);
    encodeAndCheck(OutputFormat::M4a, 16000, 1, 48, 20, 16000);
    encodeAndCheck(OutputFormat::M4a, 96000, 2, 192, 0, 48000);  // resampled to an AAC-supported rate
}

void testAacCopy() {
    fs::path dir = AUDIOCONV_TEST_MEDIA_DIR;
    for (const char* n : {"aac_lc.mp4", "aac.mkv", "aac_adts.ts"}) {
        fs::path src = dir / n, copy = g_dir / (std::string(n) + ".m4a");
        ConvertOptions m;
        m.format = OutputFormat::M4a;
        ConvertResult r = convertFile(src, copy, m);
        CHECK(r.copied);
        ConvertOptions w;
        w.wavBits = 32;
        fs::path a = g_dir / (std::string(n) + ".src.wav"), b = g_dir / (std::string(n) + ".copy.wav");
        convertFile(src, a, w);
        convertFile(copy, b, w);
        Comparison c = compareAudio(decodeAll(b), decodeAll(a), 0);
        if (!(c.framesOurs == c.framesRef && c.snr >= 199)) printComparison(n, c);
        CHECK(c.framesOurs == c.framesRef);  // gapless information carried over
        CHECK(c.snr >= 199);                 // bit-identical audio
    }
}

void makeSamples(const fs::path& dir) {
    fs::create_directories(dir);
    samples::Expected e;
    samples::writeFile(dir / "sample_sowt.mov", samples::movSowt16WithVideo(e));
    samples::writeFile(dir / "sample_in24.mov", samples::movIn24LittleEndian(e));
    samples::writeFile(dir / "sample_lpcm_float.mov", samples::movLpcmFloat32BE(e));
    samples::writeFile(dir / "sample_ulaw.mp4", samples::mp4Ulaw(e));
    samples::writeFile(dir / "sample_dts.mp4", samples::mp4Dts());
    samples::writeFile(dir / "sample_laced.mkv", samples::mkvPcmLaced(e));
    samples::writeFile(dir / "sample_video.avi", samples::aviU8WithVideo(e));
    samples::writeFile(dir / "sample_surround.wav", samples::wav24Extensible6ch(48000, 48000, e));
    std::printf("Sample files written to %s\n", dir.string().c_str());
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--make-samples") {
        makeSamples(argv[2]);
        return 0;
    }
    if (argc == 4 && std::string(argv[1]) == "--compare") {
        // audioconv_tests --compare <input media> <reference wav>: decode the input with our
        // decoders (through the full converter) and compare with a reference decode.
        try {
            fs::path tmp = fs::temp_directory_path() / ("audioconv_cmp_" + std::to_string(std::random_device{}()) + ".wav");
            ConvertOptions opt;
            opt.wavBits = 32;
            ConvertResult r = convertFile(argv[2], tmp, opt);
            AudioBuffer ours = decodeAll(tmp), ref = decodeAll(argv[3]);
            fs::remove(tmp);
            printComparison(fs::path(argv[2]).filename().string().c_str(), compareAudio(ours, ref));
            for (const auto& w : r.warnings) std::printf("    note: %s\n", w.c_str());
        } catch (const std::exception& e) {
            std::printf("%-34s ERROR: %s\n", fs::path(argv[2]).filename().string().c_str(), e.what());
            return 1;
        }
        return 0;
    }

    std::random_device rd;
    g_dir = fs::temp_directory_path() / ("audioconv_tests_" + std::to_string(rd()));
    fs::create_directories(g_dir);

    const std::vector<std::pair<const char*, std::function<void()>>> tests = {
        {"bit reader", testBitReader},
        {"G.711 tables", testG711},
        {"channel mixing", testChannelMix},
        {"WAV 16-bit", testWav},
        {"WAV extensible 24-bit 5.1 + downmix", testWavExtensibleAndDownmix},
        {"AVI with video, rec list and AVIX", testAvi},
        {"MOV sowt 16-bit, moov at end", testMovSowt},
        {"MOV in24 little-endian (v1 + enda)", testMovIn24},
        {"MOV lpcm float big-endian (v2)", testMovLpcmFloat},
        {"MP4 mu-law, moov first, co64", testMp4Ulaw},
        {"unsupported and broken files", testUnsupportedAndBroken},
        {"truncated input", testTruncated},
        {"IMDCT matches the reference formula", testImdct},
        {"Huffman decoder (AAC codebook 11)", testVlc},
        {"Xiph lacing", testXiphLacing},
        {"MKV lacing, header stripping, unknown sizes", testMkvLacing},
        {"real-world media vs FFmpeg reference (21 files)", testRealWorldMedia},
        {"forward MDCT matches the reference formula", testForwardMdct},
        {"resampler accuracy and exact length", testResampler},
        {"MP3 encoder: gapless length and quality", testMp3Encoder},
        {"M4A (AAC) encoder: gapless length and quality", testAacEncoder},
        {"AAC copied into M4A is bit-identical", testAacCopy},
    };

    for (const auto& [name, fn] : tests) {
        int before = g_failures;
        try {
            fn();
        } catch (const std::exception& ex) {
            std::fprintf(stderr, "    exception: %s\n", ex.what());
            ++g_failures;
        }
        std::printf("%s  %s\n", g_failures == before ? "pass" : "FAIL", name);
    }

    std::error_code ec;
    fs::remove_all(g_dir, ec);
    std::printf("\n%s (%d failed check%s)\n", g_failures ? "TESTS FAILED" : "All tests passed", g_failures,
                g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
