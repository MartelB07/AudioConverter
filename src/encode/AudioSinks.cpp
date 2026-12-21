#include <fstream>

#include "core/Path.h"
#include "encode/AudioSink.h"
#include "encode/aac/AacEncoder.h"
#include "encode/mp3/Mp3Encoder.h"
#include "mux/M4aWriter.h"

namespace ac {

namespace {

class WavSink : public AudioSink {
public:
    WavSink(const std::filesystem::path& p, uint32_t rate, uint16_t ch, WavSampleFormat fmt, uint32_t mask)
        : w_(p, rate, ch, fmt, mask) {}
    void write(const AudioBuffer& b) override { w_.write(b); }
    void finish() override { w_.finish(); }
    uint64_t framesWritten() const override { return w_.framesWritten(); }

private:
    WavWriter w_;
};

class Mp3Sink : public AudioSink {
public:
    Mp3Sink(const std::filesystem::path& p, uint32_t rate, uint16_t ch, int kbps) : enc_(rate, ch, kbps) {
        f_.open(p, std::ios::binary | std::ios::trunc);
        if (!f_) throw Error("cannot create '" + pathToUtf8(p) + "'");
        // Placeholder for the Info (gapless/length) frame, filled in at the end.
        std::vector<uint8_t> blank(enc_.infoFrameSize(), 0);
        put(blank);
        kbps_ = Mp3Encoder::nearestBitrate(kbps);
    }
    void write(const AudioBuffer& b) override {
        buf_.clear();
        enc_.encode(b.samples.data(), b.frames(), buf_);
        put(buf_);
        frames_ += b.frames();
    }
    void finish() override {
        buf_.clear();
        enc_.finish(buf_);
        put(buf_);
        std::vector<uint8_t> info = enc_.infoFrame(bytes_);
        f_.seekp(0);
        f_.write(reinterpret_cast<const char*>(info.data()), std::streamsize(info.size()));
        f_.flush();
        bool ok = bool(f_);
        f_.close();
        if (!ok) throw Error("failed writing the output file (is the disk full?)");
    }
    uint64_t framesWritten() const override { return frames_; }
    int bitrateKbps() const override { return kbps_; }

private:
    void put(const std::vector<uint8_t>& d) {
        f_.write(reinterpret_cast<const char*>(d.data()), std::streamsize(d.size()));
        if (!f_) throw Error("failed writing the output file (is the disk full?)");
        bytes_ += d.size();
    }
    Mp3Encoder enc_;
    std::ofstream f_;
    std::vector<uint8_t> buf_;
    uint64_t frames_ = 0, bytes_ = 0;
    int kbps_ = 0;
};

class M4aSink : public AudioSink {
public:
    M4aSink(const std::filesystem::path& p, uint32_t rate, uint16_t ch, int kbps)
        : enc_(rate, ch, kbps), w_(p, rate, ch, enc_.audioSpecificConfig(), uint32_t(enc_.bitrateKbps()) * 1000) {}
    void write(const AudioBuffer& b) override {
        out_.clear();
        enc_.encode(b.samples.data(), b.frames(), out_);
        for (const auto& f : out_) w_.addFrame(f.data(), f.size());
    }
    void finish() override {
        out_.clear();
        enc_.finish(out_);
        for (const auto& f : out_) w_.addFrame(f.data(), f.size());
        w_.finish(AacEncoder::kPriming, enc_.inputFrames());
    }
    uint64_t framesWritten() const override { return enc_.inputFrames(); }
    int bitrateKbps() const override { return enc_.bitrateKbps(); }

private:
    AacEncoder enc_;
    M4aWriter w_;
    std::vector<std::vector<uint8_t>> out_;
};

}  // namespace

std::unique_ptr<AudioSink> createWavSink(const std::filesystem::path& path, uint32_t rate, uint16_t channels,
                                         WavSampleFormat fmt, uint32_t channelMask) {
    return std::make_unique<WavSink>(path, rate, channels, fmt, channelMask);
}
std::unique_ptr<AudioSink> createMp3Sink(const std::filesystem::path& path, uint32_t rate, uint16_t channels, int kbps) {
    return std::make_unique<Mp3Sink>(path, rate, channels, kbps);
}
std::unique_ptr<AudioSink> createM4aSink(const std::filesystem::path& path, uint32_t rate, uint16_t channels, int kbps) {
    return std::make_unique<M4aSink>(path, rate, channels, kbps);
}

}  // namespace ac
