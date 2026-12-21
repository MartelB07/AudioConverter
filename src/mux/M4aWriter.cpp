#include "mux/M4aWriter.h"

#include <algorithm>
#include <cstring>

#include "core/Path.h"
#include "core/Types.h"

namespace ac {

namespace {

constexpr uint32_t kFrameDuration = 1024;
constexpr uint32_t kMovieTimescale = 1000;
constexpr uint32_t kFramesPerChunk = 32;

class Box {
public:
    std::vector<uint8_t> d;
    void u8(uint32_t v) { d.push_back(uint8_t(v)); }
    void u16(uint32_t v) { u8(v >> 8); u8(v); }
    void u24(uint32_t v) { u8(v >> 16); u16(v); }
    void u32(uint32_t v) { u16(v >> 16); u16(v); }
    void u64(uint64_t v) { u32(uint32_t(v >> 32)); u32(uint32_t(v)); }
    void tag(const char* t) { d.insert(d.end(), t, t + 4); }
    void raw(const std::vector<uint8_t>& b) { d.insert(d.end(), b.begin(), b.end()); }
    void zeros(size_t n) { d.insert(d.end(), n, 0); }
    size_t open(const char* t) {
        size_t p = d.size();
        u32(0);
        tag(t);
        return p;
    }
    size_t openFull(const char* t, uint8_t version, uint32_t flags) {
        size_t p = open(t);
        u8(version);
        u24(flags);
        return p;
    }
    void close(size_t p) {
        uint32_t s = uint32_t(d.size() - p);
        d[p] = uint8_t(s >> 24);
        d[p + 1] = uint8_t(s >> 16);
        d[p + 2] = uint8_t(s >> 8);
        d[p + 3] = uint8_t(s);
    }
    void matrix() {
        const uint32_t m[9] = {0x00010000, 0, 0, 0, 0x00010000, 0, 0, 0, 0x40000000};
        for (uint32_t v : m) u32(v);
    }
};

// MPEG-4 descriptor length (4-byte form, as most muxers write it).
void descLen(Box& b, uint32_t len) {
    b.u8(0x80 | ((len >> 21) & 0x7F));
    b.u8(0x80 | ((len >> 14) & 0x7F));
    b.u8(0x80 | ((len >> 7) & 0x7F));
    b.u8(len & 0x7F);
}

}  // namespace

M4aWriter::M4aWriter(const std::filesystem::path& path, uint32_t timescale, int channels, std::vector<uint8_t> asc,
                     uint32_t avgBitrate)
    : timescale_(timescale), channels_(channels), asc_(std::move(asc)), avgBitrate_(avgBitrate) {
    f_.open(path, std::ios::binary | std::ios::trunc);
    if (!f_) throw Error("cannot create '" + pathToUtf8(path) + "'");
    Box b;
    size_t p = b.open("ftyp");
    b.tag("M4A ");
    b.u32(0);
    b.tag("M4A ");
    b.tag("isom");
    b.tag("mp42");
    b.close(p);
    // mdat with a 64-bit size, patched in finish()
    b.u32(1);
    b.tag("mdat");
    b.u64(0);
    f_.write(reinterpret_cast<const char*>(b.d.data()), std::streamsize(b.d.size()));
    mdatStart_ = b.d.size() - 16;
}

M4aWriter::~M4aWriter() {
    if (!finished_) {
        try {
            finish(0, 0);
        } catch (...) {
        }
    }
}

void M4aWriter::addFrame(const uint8_t* data, size_t size) {
    f_.write(reinterpret_cast<const char*>(data), std::streamsize(size));
    if (!f_) throw Error("failed writing the output file (is the disk full?)");
    sizes_.push_back(uint32_t(size));
    maxFrame_ = std::max(maxFrame_, uint32_t(size));
    mdatBytes_ += size;
}

void M4aWriter::finish(uint64_t priming, uint64_t playSamples) {
    if (finished_) return;
    finished_ = true;
    const uint64_t mediaDuration = uint64_t(sizes_.size()) * kFrameDuration;
    if (priming > mediaDuration) priming = 0;
    if (playSamples == 0 || priming + playSamples > mediaDuration) playSamples = mediaDuration - priming;
    const uint64_t movieDuration = (playSamples * kMovieTimescale + timescale_ / 2) / timescale_;
    if (avgBitrate_ == 0 && mediaDuration > 0) avgBitrate_ = uint32_t(mdatBytes_ * 8 * timescale_ / mediaDuration);

    // chunk offsets (frames are contiguous in mdat)
    std::vector<uint64_t> chunkOffsets;
    uint64_t off = mdatStart_ + 16;
    for (size_t i = 0; i < sizes_.size(); ++i) {
        if (i % kFramesPerChunk == 0) chunkOffsets.push_back(off);
        off += sizes_[i];
    }
    const bool co64 = off > 0xFFFFFFFFull;

    Box b;
    size_t moov = b.open("moov");
    {
        size_t p = b.openFull("mvhd", 0, 0);
        b.u32(0);
        b.u32(0);
        b.u32(kMovieTimescale);
        b.u32(uint32_t(movieDuration));
        b.u32(0x00010000);  // rate
        b.u16(0x0100);      // volume
        b.zeros(10);
        b.matrix();
        b.zeros(24);
        b.u32(2);  // next track ID
        b.close(p);
    }
    size_t trak = b.open("trak");
    {
        size_t p = b.openFull("tkhd", 0, 3);  // enabled, in movie
        b.u32(0);
        b.u32(0);
        b.u32(1);  // track ID
        b.u32(0);
        b.u32(uint32_t(movieDuration));
        b.zeros(8);
        b.u16(0);       // layer
        b.u16(1);       // alternate group
        b.u16(0x0100);  // volume
        b.u16(0);
        b.matrix();
        b.u32(0);
        b.u32(0);
        b.close(p);
    }
    {
        size_t edts = b.open("edts");
        size_t p = b.openFull("elst", 0, 0);
        b.u32(1);
        b.u32(uint32_t(movieDuration));
        b.u32(uint32_t(priming));
        b.u32(0x00010000);
        b.close(p);
        b.close(edts);
    }
    size_t mdia = b.open("mdia");
    {
        size_t p = b.openFull("mdhd", 0, 0);
        b.u32(0);
        b.u32(0);
        b.u32(timescale_);
        b.u32(uint32_t(mediaDuration));
        b.u16(0x55C4);  // "und"
        b.u16(0);
        b.close(p);
        p = b.openFull("hdlr", 0, 0);
        b.u32(0);
        b.tag("soun");
        b.zeros(12);
        const char name[] = "SoundHandler";
        b.d.insert(b.d.end(), name, name + sizeof name);
        b.close(p);
    }
    size_t minf = b.open("minf");
    {
        size_t p = b.openFull("smhd", 0, 0);
        b.u32(0);
        b.close(p);
        size_t dinf = b.open("dinf");
        p = b.openFull("dref", 0, 0);
        b.u32(1);
        size_t url = b.openFull("url ", 0, 1);
        b.close(url);
        b.close(p);
        b.close(dinf);
    }
    size_t stbl = b.open("stbl");
    {
        size_t stsd = b.openFull("stsd", 0, 0);
        b.u32(1);
        size_t mp4a = b.open("mp4a");
        b.zeros(6);
        b.u16(1);  // data reference index
        b.zeros(8);
        b.u16(uint32_t(channels_));
        b.u16(16);
        b.u32(0);
        b.u32(timescale_ <= 65535 ? timescale_ << 16 : 0);
        size_t esds = b.openFull("esds", 0, 0);
        const uint32_t decSpecLen = uint32_t(asc_.size());
        const uint32_t decConfigLen = 13 + 5 + decSpecLen;
        const uint32_t esLen = 3 + 5 + decConfigLen + 5 + 1;
        b.u8(0x03);
        descLen(b, esLen);
        b.u16(1);  // ES_ID
        b.u8(0);
        b.u8(0x04);
        descLen(b, decConfigLen);
        b.u8(0x40);  // MPEG-4 audio
        b.u8(0x15);  // audio stream
        b.u24(std::max<uint32_t>(maxFrame_, 6144 * uint32_t(channels_) / 8));
        b.u32(std::max<uint32_t>(avgBitrate_, maxFrame_ * 8 * timescale_ / kFrameDuration));
        b.u32(avgBitrate_);
        b.u8(0x05);
        descLen(b, decSpecLen);
        b.raw(asc_);
        b.u8(0x06);
        descLen(b, 1);
        b.u8(0x02);
        b.close(esds);
        b.close(mp4a);
        b.close(stsd);

        size_t p = b.openFull("stts", 0, 0);
        b.u32(1);
        b.u32(uint32_t(sizes_.size()));
        b.u32(kFrameDuration);
        b.close(p);

        p = b.openFull("stsc", 0, 0);
        const uint32_t full = uint32_t(sizes_.size() / kFramesPerChunk);
        const uint32_t rest = uint32_t(sizes_.size() % kFramesPerChunk);
        b.u32((full ? 1 : 0) + (rest ? 1 : 0));
        if (full) {
            b.u32(1);
            b.u32(kFramesPerChunk);
            b.u32(1);
        }
        if (rest) {
            b.u32(full + 1);
            b.u32(rest);
            b.u32(1);
        }
        b.close(p);

        p = b.openFull("stsz", 0, 0);
        b.u32(0);
        b.u32(uint32_t(sizes_.size()));
        for (uint32_t s : sizes_) b.u32(s);
        b.close(p);

        p = b.openFull(co64 ? "co64" : "stco", 0, 0);
        b.u32(uint32_t(chunkOffsets.size()));
        for (uint64_t o : chunkOffsets) {
            if (co64) b.u64(o);
            else b.u32(uint32_t(o));
        }
        b.close(p);
    }
    b.close(stbl);
    b.close(minf);
    b.close(mdia);
    b.close(trak);
    b.close(moov);

    f_.write(reinterpret_cast<const char*>(b.d.data()), std::streamsize(b.d.size()));
    // patch the mdat size
    uint64_t mdatSize = 16 + mdatBytes_;
    uint8_t sz[8];
    for (int i = 0; i < 8; ++i) sz[i] = uint8_t(mdatSize >> (56 - 8 * i));
    f_.seekp(std::streamoff(mdatStart_ + 8));
    f_.write(reinterpret_cast<const char*>(sz), 8);
    f_.flush();
    bool ok = bool(f_);
    f_.close();
    if (!ok) throw Error("failed writing the output file (is the disk full?)");
}

}  // namespace ac
