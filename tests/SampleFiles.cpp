#include "SampleFiles.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

#include "decode/Decoder.h"

namespace samples {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct W {
    Bytes d;
    void u8(uint32_t v) { d.push_back(uint8_t(v)); }
    void le16(uint32_t v) { u8(v); u8(v >> 8); }
    void le24(uint32_t v) { u8(v); u8(v >> 8); u8(v >> 16); }
    void le32(uint32_t v) { le16(v); le16(v >> 16); }
    void be16(uint32_t v) { u8(v >> 8); u8(v); }
    void be32(uint32_t v) { be16(v >> 16); be16(v); }
    void be64(uint64_t v) { be32(uint32_t(v >> 32)); be32(uint32_t(v)); }
    void tag(const char* t) { d.insert(d.end(), t, t + 4); }
    void raw(const Bytes& b) { d.insert(d.end(), b.begin(), b.end()); }
    void zeros(size_t n) { d.insert(d.end(), n, 0); }

    // MP4 boxes (big-endian size first)
    size_t box(const char* t) {
        size_t p = d.size();
        be32(0);
        tag(t);
        return p;
    }
    void endBox(size_t p) {
        uint32_t s = uint32_t(d.size() - p);
        d[p] = uint8_t(s >> 24);
        d[p + 1] = uint8_t(s >> 16);
        d[p + 2] = uint8_t(s >> 8);
        d[p + 3] = uint8_t(s);
    }
    // RIFF chunks (id first, little-endian size, word aligned)
    size_t chunk(const char* id) {
        size_t p = d.size();
        tag(id);
        le32(0);
        return p;
    }
    size_t list(const char* id, const char* type) {
        size_t p = chunk(id);
        tag(type);
        return p;
    }
    void endChunk(size_t p) {
        uint32_t s = uint32_t(d.size() - p - 8);
        d[p + 4] = uint8_t(s);
        d[p + 5] = uint8_t(s >> 8);
        d[p + 6] = uint8_t(s >> 16);
        d[p + 7] = uint8_t(s >> 24);
        if (s & 1) u8(0);
    }
};

int sineInt(uint32_t i, int ch, uint32_t rate, double amp) {
    double f = 440.0 * (ch + 1);
    return int(std::lround(amp * std::sin(2 * kPi * f * i / rate)));
}

// ---- MP4 / MOV builder ----

struct TrackSpec {
    const char* handler;
    Bytes sampleEntry;  // full box
    std::vector<Bytes> chunks;
    std::vector<uint32_t> samplesPerChunk;
    uint32_t constSampleSize = 0;
    std::vector<uint32_t> sampleSizes;
    uint32_t timescale = 1000;
    uint32_t duration = 0;
};

Bytes buildTrak(const TrackSpec& t, const std::vector<uint64_t>& offsets, bool co64, uint32_t trackId) {
    W w;
    size_t trak = w.box("trak");
    size_t tkhd = w.box("tkhd");
    w.be32(0);
    w.be32(0);
    w.be32(0);
    w.be32(trackId);
    w.zeros(68);
    w.endBox(tkhd);
    size_t mdia = w.box("mdia");
    size_t mdhd = w.box("mdhd");
    w.be32(0);
    w.be32(0);
    w.be32(0);
    w.be32(t.timescale);
    w.be32(t.duration);
    w.be16(0x15C7);  // "eng"
    w.be16(0);
    w.endBox(mdhd);
    size_t hdlr = w.box("hdlr");
    w.be32(0);
    w.tag("mhlr");
    w.tag(t.handler);
    w.zeros(12);
    w.u8(0);
    w.endBox(hdlr);
    size_t minf = w.box("minf");
    size_t stbl = w.box("stbl");

    size_t stsd = w.box("stsd");
    w.be32(0);
    w.be32(1);
    w.raw(t.sampleEntry);
    w.endBox(stsd);

    uint32_t total = 0;
    for (uint32_t n : t.samplesPerChunk) total += n;
    size_t stts = w.box("stts");
    w.be32(0);
    w.be32(1);
    w.be32(total);
    w.be32(1);
    w.endBox(stts);

    std::vector<std::pair<uint32_t, uint32_t>> runs;
    for (size_t i = 0; i < t.samplesPerChunk.size(); ++i)
        if (runs.empty() || runs.back().second != t.samplesPerChunk[i])
            runs.push_back({uint32_t(i + 1), t.samplesPerChunk[i]});
    size_t stsc = w.box("stsc");
    w.be32(0);
    w.be32(uint32_t(runs.size()));
    for (auto& r : runs) {
        w.be32(r.first);
        w.be32(r.second);
        w.be32(1);
    }
    w.endBox(stsc);

    size_t stsz = w.box("stsz");
    w.be32(0);
    w.be32(t.constSampleSize);
    w.be32(total);
    if (t.constSampleSize == 0)
        for (uint32_t s : t.sampleSizes) w.be32(s);
    w.endBox(stsz);

    size_t stco = w.box(co64 ? "co64" : "stco");
    w.be32(0);
    w.be32(uint32_t(offsets.size()));
    for (uint64_t o : offsets) {
        if (co64) w.be64(o);
        else w.be32(uint32_t(o));
    }
    w.endBox(stco);

    w.endBox(stbl);
    w.endBox(minf);
    w.endBox(mdia);
    w.endBox(trak);
    return w.d;
}

Bytes buildMp4(const TrackSpec& audio, const char* brand, bool moovFirst, bool withVideo, bool co64) {
    TrackSpec video;
    video.handler = "vide";
    {
        W e;
        size_t b = e.box("avc1");
        e.zeros(78);
        e.endBox(b);
        video.sampleEntry = e.d;
    }
    for (size_t i = 0; i < audio.chunks.size(); ++i) {
        video.chunks.push_back(Bytes(77, 0xAB));
        video.samplesPerChunk.push_back(1);
    }
    video.constSampleSize = 77;

    Bytes ftyp;
    if (brand) {
        W f;
        size_t b = f.box("ftyp");
        f.tag(brand);
        f.be32(0);
        f.tag(brand);
        f.endBox(b);
        ftyp = f.d;
    }

    // mdat payload, interleaving video and audio chunks.
    Bytes payload;
    std::vector<uint64_t> audioRel, videoRel;
    for (size_t i = 0; i < audio.chunks.size(); ++i) {
        if (withVideo) {
            videoRel.push_back(payload.size());
            payload.insert(payload.end(), video.chunks[i].begin(), video.chunks[i].end());
        }
        audioRel.push_back(payload.size());
        payload.insert(payload.end(), audio.chunks[i].begin(), audio.chunks[i].end());
    }

    auto moov = [&](uint64_t mdatBody) {
        W m;
        size_t b = m.box("moov");
        size_t mvhd = m.box("mvhd");
        m.zeros(100);
        m.endBox(mvhd);
        auto shift = [&](const std::vector<uint64_t>& rel) {
            std::vector<uint64_t> abs;
            for (uint64_t r : rel) abs.push_back(mdatBody + r);
            return abs;
        };
        if (withVideo) m.raw(buildTrak(video, shift(videoRel), co64, 1));
        m.raw(buildTrak(audio, shift(audioRel), co64, 2));
        m.endBox(b);
        return m.d;
    };

    W out;
    out.raw(ftyp);
    if (moovFirst) {
        size_t moovSize = moov(0).size();
        out.raw(moov(ftyp.size() + moovSize + 8));
    }
    size_t mdat = out.box("mdat");
    out.raw(payload);
    out.endBox(mdat);
    if (!moovFirst) out.raw(moov(mdat + 8));
    return out.d;
}

Bytes soundEntry(const char* type, int version, uint16_t ch, uint16_t sampleSize, uint32_t rate, const Bytes& ext,
                 const Bytes& children) {
    W w;
    size_t b = w.box(type);
    w.zeros(6);
    w.be16(1);
    w.be16(uint32_t(version));
    w.be16(0);
    w.be32(0);
    w.be16(version == 2 ? 3 : ch);
    w.be16(version == 2 ? 16 : sampleSize);
    w.be16(version == 2 ? 0xFFFE : 0);
    w.be16(0);
    w.be32(version == 2 ? 0x00010000u : (rate << 16));
    w.raw(ext);
    w.raw(children);
    w.endBox(b);
    return w.d;
}

}  // namespace

void writeFile(const std::filesystem::path& p, const Bytes& b) {
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    f.write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
    if (!f) throw std::runtime_error("cannot write test file");
}

Bytes wav16(uint32_t rate, uint16_t channels, uint32_t frames, Expected& e) {
    e = {rate, channels, {}};
    W w;
    size_t riff = w.list("RIFF", "WAVE");
    size_t fmt = w.chunk("fmt ");
    w.le16(1);
    w.le16(channels);
    w.le32(rate);
    w.le32(rate * channels * 2);
    w.le16(channels * 2);
    w.le16(16);
    w.endChunk(fmt);
    size_t data = w.chunk("data");
    for (uint32_t i = 0; i < frames; ++i)
        for (int c = 0; c < channels; ++c) {
            int v = sineInt(i, c, rate, 30000);
            if (i == 7) v = (c == 0) ? -32768 : 32767;  // full-scale extremes
            w.le16(uint16_t(int16_t(v)));
            e.samples.push_back(v / 32768.0f);
        }
    w.endChunk(data);
    w.endChunk(riff);
    return w.d;
}

Bytes wav24Extensible6ch(uint32_t rate, uint32_t frames, Expected& e) {
    e = {rate, 6, {}};
    W w;
    size_t riff = w.list("RIFF", "WAVE");
    size_t fmt = w.chunk("fmt ");
    w.le16(0xFFFE);
    w.le16(6);
    w.le32(rate);
    w.le32(rate * 18);
    w.le16(18);
    w.le16(24);
    w.le16(22);
    w.le16(24);
    w.le32(0x3F);
    w.le32(1);
    w.le16(0);
    w.le16(0x10);
    const uint8_t tail[8] = {0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71};
    w.d.insert(w.d.end(), tail, tail + 8);
    w.endChunk(fmt);
    size_t list = w.list("LIST", "INFO");  // unrelated chunk the reader must skip
    w.endChunk(list);
    size_t data = w.chunk("data");
    for (uint32_t i = 0; i < frames; ++i)
        for (int c = 0; c < 6; ++c) {
            int v = sineInt(i, c, rate, 8000000);
            w.le24(uint32_t(v) & 0xFFFFFF);
            e.samples.push_back(v / 8388608.0f);
        }
    w.endChunk(data);
    w.endChunk(riff);
    return w.d;
}

Bytes aviU8WithVideo(Expected& e) {
    const uint32_t rate = 8000;
    e = {rate, 1, {}};
    uint32_t n = 0;
    auto audio = [&](uint32_t len) {
        Bytes b;
        for (uint32_t i = 0; i < len; ++i, ++n) {
            int v = 128 + sineInt(n, 0, rate, 100);
            b.push_back(uint8_t(v));
            e.samples.push_back((v - 128) / 128.0f);
        }
        return b;
    };
    const uint32_t sizes[] = {333, 517, 1, 800, 799, 250};

    W w;
    size_t riff = w.list("RIFF", "AVI ");
    size_t hdrl = w.list("LIST", "hdrl");
    size_t avih = w.chunk("avih");
    w.zeros(56);
    w.endChunk(avih);
    // video stream 00
    size_t strl = w.list("LIST", "strl");
    size_t strh = w.chunk("strh");
    w.tag("vids");
    w.tag("MJPG");
    w.zeros(12);
    w.le32(1);   // scale
    w.le32(25);  // rate
    w.le32(0);
    w.le32(8);  // length
    w.zeros(20);
    w.endChunk(strh);
    size_t strf = w.chunk("strf");
    w.le32(40);
    w.le32(16);
    w.le32(16);
    w.le16(1);
    w.le16(24);
    w.tag("MJPG");
    w.zeros(20);
    w.endChunk(strf);
    w.endChunk(strl);
    // audio stream 01
    strl = w.list("LIST", "strl");
    strh = w.chunk("strh");
    w.tag("auds");
    w.zeros(4);
    w.zeros(12);
    w.le32(1);
    w.le32(rate);
    w.le32(0);
    w.le32(333 + 517 + 1 + 800 + 799 + 250);
    w.zeros(20);
    w.endChunk(strh);
    strf = w.chunk("strf");
    w.le16(1);
    w.le16(1);
    w.le32(rate);
    w.le32(rate);
    w.le16(1);
    w.le16(8);
    w.le16(0);
    w.endChunk(strf);
    w.endChunk(strl);
    w.endChunk(hdrl);

    size_t junk = w.chunk("JUNK");
    w.zeros(3);
    w.endChunk(junk);

    size_t movi = w.list("LIST", "movi");
    for (int i = 0; i < 3; ++i) {
        size_t v = w.chunk("00dc");
        w.raw(Bytes(101, 0xEE));
        w.endChunk(v);
        size_t a = w.chunk("01wb");
        w.raw(audio(sizes[i]));
        w.endChunk(a);
    }
    size_t rec = w.list("LIST", "rec ");
    size_t v = w.chunk("00dc");
    w.raw(Bytes(55, 0xEE));
    w.endChunk(v);
    size_t a = w.chunk("01wb");
    w.raw(audio(sizes[3]));
    w.endChunk(a);
    w.endChunk(rec);
    w.endChunk(movi);
    size_t idx = w.chunk("idx1");
    w.zeros(32);
    w.endChunk(idx);
    w.endChunk(riff);

    // OpenDML continuation segment
    size_t avix = w.list("RIFF", "AVIX");
    movi = w.list("LIST", "movi");
    for (int i = 4; i < 6; ++i) {
        size_t a2 = w.chunk("01wb");
        w.raw(audio(sizes[i]));
        w.endChunk(a2);
        size_t ix = w.chunk("ix01");
        w.zeros(24);
        w.endChunk(ix);
    }
    w.endChunk(movi);
    w.endChunk(avix);
    return w.d;
}

Bytes movSowt16WithVideo(Expected& e) {
    const uint32_t rate = 48000;
    e = {rate, 2, {}};
    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("sowt", 0, 2, 16, rate, {}, {});
    t.constSampleSize = 1;
    t.timescale = rate;
    uint32_t n = 0;
    for (int c = 0; c < 20; ++c) {
        uint32_t frames = c < 10 ? 1000 : 1400;
        W chunk;
        for (uint32_t i = 0; i < frames; ++i, ++n)
            for (int ch = 0; ch < 2; ++ch) {
                int v = sineInt(n, ch, rate, 20000);
                chunk.le16(uint16_t(int16_t(v)));
                e.samples.push_back(v / 32768.0f);
            }
        t.chunks.push_back(chunk.d);
        t.samplesPerChunk.push_back(frames);
    }
    t.duration = n;
    return buildMp4(t, nullptr, false, true, false);
}

Bytes movIn24LittleEndian(Expected& e) {
    const uint32_t rate = 44100;
    e = {rate, 2, {}};
    W ext;
    ext.be32(1);
    ext.be32(3);
    ext.be32(6);
    ext.be32(3);
    W kids;
    size_t wave = kids.box("wave");
    size_t frma = kids.box("frma");
    kids.tag("in24");
    kids.endBox(frma);
    size_t enda = kids.box("enda");
    kids.be16(1);
    kids.endBox(enda);
    kids.be32(8);  // terminator atom
    kids.be32(0);
    kids.endBox(wave);

    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("in24", 1, 2, 16, rate, ext.d, kids.d);
    t.constSampleSize = 1;
    t.timescale = rate;
    uint32_t n = 0, total = 5000;
    while (n < total) {
        uint32_t frames = std::min<uint32_t>(1024, total - n);
        W chunk;
        for (uint32_t i = 0; i < frames; ++i, ++n)
            for (int ch = 0; ch < 2; ++ch) {
                int v = sineInt(n, ch, rate, 7000000);
                chunk.le24(uint32_t(v) & 0xFFFFFF);
                e.samples.push_back(v / 8388608.0f);
            }
        t.chunks.push_back(chunk.d);
        t.samplesPerChunk.push_back(frames);
    }
    t.duration = n;
    return buildMp4(t, "qt  ", true, false, false);
}

Bytes movLpcmFloat32BE(Expected& e) {
    const uint32_t rate = 96000;
    e = {rate, 1, {}};
    W ext;
    ext.be32(72);
    double r = rate;
    uint64_t rb;
    std::memcpy(&rb, &r, 8);
    ext.be64(rb);
    ext.be32(1);
    ext.be32(0x7F000000);
    ext.be32(32);
    ext.be32(1 | 2);  // float, big-endian
    ext.be32(4);
    ext.be32(1);

    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("lpcm", 2, 1, 16, rate, ext.d, {});
    t.constSampleSize = 4;
    t.timescale = rate;
    uint32_t n = 0;
    for (int c = 0; c < 6; ++c) {
        W chunk;
        for (uint32_t i = 0; i < 500; ++i, ++n) {
            float v = float(0.75 * std::sin(2 * kPi * 1000.0 * n / rate));
            if (n == 3) v = -1.0f;
            uint32_t b;
            std::memcpy(&b, &v, 4);
            chunk.be32(b);
            e.samples.push_back(v);
        }
        t.chunks.push_back(chunk.d);
        t.samplesPerChunk.push_back(500);
    }
    t.duration = n;
    return buildMp4(t, "qt  ", false, true, false);
}

Bytes mp4Ulaw(Expected& e) {
    const uint32_t rate = 8000;
    e = {rate, 1, {}};
    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("ulaw", 0, 1, 16, rate, {}, {});
    t.timescale = rate;
    uint32_t n = 0;
    for (int c = 0; c < 8; ++c) {
        Bytes chunk;
        for (uint32_t i = 0; i < 250; ++i, ++n) {
            uint8_t b = uint8_t((n * 37) & 0xFF);
            chunk.push_back(b);
            e.samples.push_back(ac::mulawToLinear(b) / 32768.0f);
            t.sampleSizes.push_back(1);
        }
        t.chunks.push_back(chunk);
        t.samplesPerChunk.push_back(250);
    }
    t.duration = n;
    return buildMp4(t, "isom", true, true, true);
}

Bytes mp4Dts() {
    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("dtsc", 0, 2, 16, 48000, {}, {});
    t.timescale = 48000;
    t.chunks.push_back(Bytes(400, 0x0B));
    t.samplesPerChunk.push_back(2);
    t.sampleSizes = {200, 200};
    t.duration = 3072;
    return buildMp4(t, "isom", false, false, false);
}

namespace {

// Matroska element helpers: ID bytes, 8-byte size (or "unknown"), payload.
void ebmlId(Bytes& b, uint32_t id) {
    int n = id > 0xFFFFFF ? 4 : id > 0xFFFF ? 3 : id > 0xFF ? 2 : 1;
    for (int i = n - 1; i >= 0; --i) b.push_back(uint8_t(id >> (8 * i)));
}
Bytes el(uint32_t id, const Bytes& data) {
    Bytes b;
    ebmlId(b, id);
    b.push_back(0x01);
    for (int i = 6; i >= 0; --i) b.push_back(uint8_t(uint64_t(data.size()) >> (8 * i)));
    b.insert(b.end(), data.begin(), data.end());
    return b;
}
Bytes elUnknown(uint32_t id) {
    Bytes b;
    ebmlId(b, id);
    const uint8_t u[8] = {0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    b.insert(b.end(), u, u + 8);
    return b;
}
Bytes elUint(uint32_t id, uint64_t v) {
    Bytes d;
    for (int i = 7; i >= 0; --i) d.push_back(uint8_t(v >> (8 * i)));
    return el(id, d);
}
Bytes elFloat(uint32_t id, double v) {
    uint64_t bits;
    std::memcpy(&bits, &v, 8);
    return elUint(id, bits);
}
Bytes elStr(uint32_t id, const char* s) { return el(id, Bytes(s, s + std::strlen(s))); }
Bytes cat(std::initializer_list<Bytes> parts) {
    Bytes b;
    for (const auto& p : parts) b.insert(b.end(), p.begin(), p.end());
    return b;
}

}  // namespace

Bytes mkvPcmLaced(Expected& e) {
    e = {8000, 1, {}};
    int counter = 0;
    // A PCM frame of n samples whose values are multiples of 256, so the first byte
    // (low byte of the first sample) is always 0x00 and can be header-stripped.
    auto frame = [&](int n) {
        Bytes f;
        for (int i = 0; i < n; ++i, ++counter) {
            int v = ((counter * 37) % 200 - 100) * 256;
            f.push_back(uint8_t(v));
            f.push_back(uint8_t(v >> 8));
            e.samples.push_back(v / 32768.0f);
        }
        return Bytes(f.begin() + 1, f.end());  // stripped
    };
    auto block = [&](uint8_t lacingBits, const std::vector<Bytes>& frames, bool simple) {
        Bytes d = {0x81, 0x00, 0x00, uint8_t((simple ? 0x80 : 0x00) | (lacingBits << 1))};
        if (lacingBits) d.push_back(uint8_t(frames.size() - 1));
        if (lacingBits == 1) {  // Xiph
            for (size_t i = 0; i + 1 < frames.size(); ++i) {
                size_t s = frames[i].size();
                while (s >= 255) d.push_back(255), s -= 255;
                d.push_back(uint8_t(s));
            }
        } else if (lacingBits == 3) {  // EBML: first size, then signed differences (2-byte vints)
            size_t first = frames[0].size();
            d.push_back(uint8_t(0x40 | (first >> 8)));
            d.push_back(uint8_t(first));
            for (size_t i = 1; i + 1 < frames.size(); ++i) {
                int diff = int(frames[i].size()) - int(frames[i - 1].size());
                int v = diff + 8191;
                d.push_back(uint8_t(0x40 | (v >> 8)));
                d.push_back(uint8_t(v));
            }
        }
        for (const auto& f : frames) d.insert(d.end(), f.begin(), f.end());
        return simple ? el(0xA3, d) : el(0xA0, el(0xA1, d));
    };
    Bytes videoBlock = el(0xA3, cat({Bytes{0x82, 0x00, 0x00, 0x80}, Bytes(50, 0xEE)}));

    Bytes header = el(0x1A45DFA3, cat({elStr(0x4282, "matroska"), elUint(0x4287, 4)}));
    Bytes info = el(0x1549A966, cat({elUint(0x2AD7B1, 1000000), elFloat(0x4489, 1000.0)}));
    Bytes audioTrack = el(0xAE, cat({elUint(0xD7, 1), elUint(0x83, 2), elStr(0x86, "A_PCM/INT/LIT"),
                                     el(0xE1, cat({elFloat(0xB5, 8000.0), elUint(0x9F, 1), elUint(0x6264, 16)})),
                                     el(0x6D80, el(0x6240, el(0x5034, cat({elUint(0x4254, 3), el(0x4255, Bytes{0x00})}))))}));
    Bytes videoTrack = el(0xAE, cat({elUint(0xD7, 2), elUint(0x83, 1), elStr(0x86, "V_TEST")}));
    Bytes tracks = el(0x1654AE6B, cat({audioTrack, videoTrack}));

    Bytes cluster1 = cat({elUnknown(0x1F43B675), elUint(0xE7, 0), videoBlock,
                          block(1, {frame(100), frame(300), frame(7)}, true),                // Xiph
                          block(3, {frame(50), frame(180), frame(20), frame(64)}, false)});  // EBML, in a BlockGroup
    Bytes cluster2 = cat({elUnknown(0x1F43B675), elUint(0xE7, 100), videoBlock,
                          block(2, {frame(40), frame(40), frame(40)}, true),  // fixed
                          block(0, {frame(123)}, true)});                     // no lacing
    Bytes out = header;
    Bytes seg = elUnknown(0x18538067);
    out.insert(out.end(), seg.begin(), seg.end());
    for (const Bytes* p : {&info, &tracks, &cluster1, &cluster2}) out.insert(out.end(), p->begin(), p->end());
    return out;
}

Bytes mp4AacGarbage() {
    W kids;
    size_t esds = kids.box("esds");
    kids.be32(0);
    kids.u8(0x03);
    kids.u8(25);
    kids.be16(1);
    kids.u8(0);
    kids.u8(0x04);
    kids.u8(17);
    kids.u8(0x40);
    kids.u8(0x15);
    kids.zeros(3);
    kids.be32(128000);
    kids.be32(128000);
    kids.u8(0x05);
    kids.u8(2);
    kids.u8(0x12);
    kids.u8(0x10);
    kids.endBox(esds);

    TrackSpec t;
    t.handler = "soun";
    t.sampleEntry = soundEntry("mp4a", 0, 2, 16, 44100, {}, kids.d);
    t.timescale = 44100;
    for (int c = 0; c < 2; ++c) {
        t.chunks.push_back(Bytes(500, 0x21));
        t.samplesPerChunk.push_back(5);
        for (int i = 0; i < 5; ++i) t.sampleSizes.push_back(100);
    }
    t.duration = 10 * 1024;
    return buildMp4(t, "isom", false, true, false);
}

Bytes mp4WithoutMoov() {
    W w;
    size_t f = w.box("ftyp");
    w.tag("isom");
    w.be32(0);
    w.endBox(f);
    size_t m = w.box("mdat");
    w.zeros(1000);
    w.endBox(m);
    return w.d;
}

}  // namespace samples
