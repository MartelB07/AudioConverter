#include "encode/WavWriter.h"

#include <cmath>
#include <cstring>

#include "core/Path.h"

namespace ac {

namespace {

void put16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(uint8_t(x));
    v.push_back(uint8_t(x >> 8));
}
void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int i = 0; i < 4; ++i) v.push_back(uint8_t(x >> (8 * i)));
}
void put64(std::vector<uint8_t>& v, uint64_t x) {
    for (int i = 0; i < 8; ++i) v.push_back(uint8_t(x >> (8 * i)));
}
void putTag(std::vector<uint8_t>& v, const char* t) { v.insert(v.end(), t, t + 4); }

int32_t toInt(float x, float scale, int32_t lo, int32_t hi) {
    float v = x * scale;
    if (!(v > float(lo))) return lo;  // also maps NaN to lo
    if (v >= float(hi)) return hi;
    return int32_t(v + (v >= 0 ? 0.5f : -0.5f));  // round half away from zero
}

}  // namespace

WavWriter::WavWriter(const std::filesystem::path& path, uint32_t sampleRate, uint16_t channels, WavSampleFormat fmt,
                     uint32_t channelMask)
    : rate_(sampleRate), channels_(channels), fmt_(fmt), mask_(channelMask ? channelMask : defaultChannelMask(channels)) {
    bytesPerSample_ = fmt == WavSampleFormat::Int16 ? 2 : fmt == WavSampleFormat::Int24 ? 3 : 4;
    f_.open(path, std::ios::binary | std::ios::trunc);
    if (!f_) throw Error("cannot create '" + pathToUtf8(path) + "'");
    writeHeader();
}

WavWriter::~WavWriter() {
    if (!finished_) {
        try {
            finish();
        } catch (...) {
        }
    }
}

void WavWriter::writeHeader() {
    std::vector<uint8_t> h;
    bool isFloat = fmt_ == WavSampleFormat::Float32;
    bool extensible = channels_ > 2 || bytesPerSample_ > 2;
    if (isFloat && channels_ <= 2) extensible = false;

    putTag(h, "RIFF");
    put32(h, 0);  // patched in finish()
    putTag(h, "WAVE");
    // Placeholder that finish() turns into a 'ds64' chunk if the file needs RF64.
    putTag(h, "JUNK");
    put32(h, 28);
    h.insert(h.end(), 28, 0);

    putTag(h, "fmt ");
    put32(h, extensible ? 40 : 16);
    put16(h, extensible ? 0xFFFE : (isFloat ? 3 : 1));
    put16(h, channels_);
    put32(h, rate_);
    put32(h, rate_ * channels_ * uint32_t(bytesPerSample_));
    put16(h, uint16_t(channels_ * bytesPerSample_));
    put16(h, uint16_t(bytesPerSample_ * 8));
    if (extensible) {
        put16(h, 22);
        put16(h, uint16_t(bytesPerSample_ * 8));
        put32(h, mask_);
        // KSDATAFORMAT_SUBTYPE_PCM / _IEEE_FLOAT: {0000000X-0000-0010-8000-00AA00389B71}
        put32(h, isFloat ? 3 : 1);
        put16(h, 0x0000);
        put16(h, 0x0010);
        const uint8_t tail[8] = {0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71};
        h.insert(h.end(), tail, tail + 8);
    }
    putTag(h, "data");
    put32(h, 0);  // patched in finish()

    f_.write(reinterpret_cast<const char*>(h.data()), std::streamsize(h.size()));
    dataStart_ = h.size();
}

void WavWriter::write(const AudioBuffer& buf) {
    if (buf.channels != channels_) throw Error("internal error: channel count changed mid-stream");
    const size_t n = buf.samples.size();
    scratch_.resize(n * size_t(bytesPerSample_));
    uint8_t* o = scratch_.data();
    const float* s = buf.samples.data();
    switch (fmt_) {
        case WavSampleFormat::Int16:
            for (size_t i = 0; i < n; ++i) {
                int32_t v = toInt(s[i], 32768.0f, -32768, 32767);
                o[2 * i] = uint8_t(v);
                o[2 * i + 1] = uint8_t(v >> 8);
            }
            break;
        case WavSampleFormat::Int24:
            for (size_t i = 0; i < n; ++i) {
                int32_t v = toInt(s[i], 8388608.0f, -8388608, 8388607);
                o[3 * i] = uint8_t(v);
                o[3 * i + 1] = uint8_t(v >> 8);
                o[3 * i + 2] = uint8_t(v >> 16);
            }
            break;
        case WavSampleFormat::Float32:
            for (size_t i = 0; i < n; ++i) {
                uint32_t b;
                std::memcpy(&b, &s[i], 4);
                o[4 * i] = uint8_t(b);
                o[4 * i + 1] = uint8_t(b >> 8);
                o[4 * i + 2] = uint8_t(b >> 16);
                o[4 * i + 3] = uint8_t(b >> 24);
            }
            break;
    }
    f_.write(reinterpret_cast<const char*>(o), std::streamsize(scratch_.size()));
    if (!f_) throw Error("failed writing the output file (is the disk full?)");
    dataBytes_ += scratch_.size();
    frames_ += buf.frames();
}

void WavWriter::finish() {
    if (finished_) return;
    finished_ = true;
    if (dataBytes_ & 1) f_.put(0);  // chunks are word-aligned

    uint64_t fileSize = dataStart_ + dataBytes_ + (dataBytes_ & 1);
    std::vector<uint8_t> v;
    if (fileSize - 8 <= 0xFFFFFFFFull) {
        put32(v, uint32_t(fileSize - 8));
        f_.seekp(4);
        f_.write(reinterpret_cast<const char*>(v.data()), 4);
        v.clear();
        put32(v, uint32_t(dataBytes_));
        f_.seekp(std::streamoff(dataStart_ - 4));
        f_.write(reinterpret_cast<const char*>(v.data()), 4);
    } else {
        // RF64: sizes live in the ds64 chunk; the 32-bit fields are set to 0xFFFFFFFF.
        putTag(v, "RF64");
        put32(v, 0xFFFFFFFF);
        f_.seekp(0);
        f_.write(reinterpret_cast<const char*>(v.data()), 8);
        v.clear();
        putTag(v, "ds64");
        put32(v, 28);
        put64(v, fileSize - 8);
        put64(v, dataBytes_);
        put64(v, frames_);
        put32(v, 0);
        f_.seekp(12);
        f_.write(reinterpret_cast<const char*>(v.data()), std::streamsize(v.size()));
        v.clear();
        put32(v, 0xFFFFFFFF);
        f_.seekp(std::streamoff(dataStart_ - 4));
        f_.write(reinterpret_cast<const char*>(v.data()), 4);
    }
    f_.flush();
    bool ok = bool(f_);
    f_.close();
    if (!ok) throw Error("failed writing the output file (is the disk full?)");
}

}  // namespace ac
