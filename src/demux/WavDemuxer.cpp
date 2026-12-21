// WAV / RF64 / BW64 reader.
#include <algorithm>
#include <cstring>

#include "demux/Demuxer.h"
#include "demux/WaveFormat.h"

namespace ac {

namespace {

class WavDemuxer : public Demuxer {
public:
    explicit WavDemuxer(std::unique_ptr<FileReader> r) : r_(std::move(r)) { parse(); }

    const char* formatName() const override { return "WAV"; }

    bool readPacket(Packet& pkt) override {
        if (pos_ >= dataEnd_) return false;
        size_t align = std::max<size_t>(1, streams_[0].blockAlign);
        size_t want = std::max(align, (size_t(64 * 1024) / align) * align);
        want = size_t(std::min<uint64_t>(want, dataEnd_ - pos_));
        pkt.data.resize(want);
        r_->seek(pos_);
        size_t got = r_->readSome(pkt.data.data(), want);
        pkt.data.resize(got);
        pos_ += got;
        if (got < want) {
            truncated_ = true;
            pos_ = dataEnd_;
        }
        return got > 0;
    }

    double progress() const override {
        if (dataEnd_ <= dataStart_) return 1.0;
        return double(pos_ - dataStart_) / double(dataEnd_ - dataStart_);
    }

private:
    void parse() {
        uint32_t riff = r_->fourccBE();
        r_->u32le();  // RIFF size (unreliable; we use chunk sizes and the file size instead)
        r_->fourccBE();  // "WAVE"
        bool rf64 = riff == fourcc("RF64") || riff == fourcc("BW64");
        uint64_t ds64DataSize = 0;
        bool haveFmt = false, haveData = false;
        StreamInfo s;
        s.type = StreamType::Audio;

        while (r_->tell() + 8 <= r_->size() && !(haveFmt && haveData)) {
            uint64_t chunkStart = r_->tell();
            uint32_t id = r_->fourccBE();
            uint64_t size = r_->u32le();
            uint64_t body = chunkStart + 8;

            if (id == fourcc("ds64") && rf64) {
                r_->u64le();  // RIFF size
                ds64DataSize = r_->u64le();
            } else if (id == fourcc("fmt ")) {
                auto fmt = r_->bytes(size_t(std::min<uint64_t>(size, 4096)));
                parseWaveFormatEx(fmt.data(), fmt.size(), s);
                haveFmt = true;
            } else if (id == fourcc("data")) {
                dataStart_ = body;
                if (size == 0xFFFFFFFF && rf64) size = ds64DataSize;
                // Size 0 or larger than the file happens with interrupted/streamed recordings.
                if (size == 0 || body + size > r_->size()) {
                    if (body + size > r_->size()) truncated_ = size != 0xFFFFFFFF;
                    size = r_->size() - body;
                }
                dataEnd_ = body + size;
                haveData = true;
            }
            r_->seek(body + size + (size & 1));
        }
        if (!haveFmt) throw Error("WAV file has no format chunk");
        if (!haveData) throw Error("WAV file has no audio data");

        if (s.blockAlign && s.sampleRate) {
            double bytesPerSec = isPcm(s.codec) ? double(s.blockAlign) * s.sampleRate : s.bitrate / 8.0;
            if (bytesPerSec > 0) s.duration = double(dataEnd_ - dataStart_) / bytesPerSec;
        }
        duration_ = s.duration;
        streams_.push_back(s);
        selected_ = 0;
        pos_ = dataStart_;
    }

    std::unique_ptr<FileReader> r_;
    uint64_t dataStart_ = 0, dataEnd_ = 0, pos_ = 0;
};

}  // namespace

std::unique_ptr<Demuxer> createWavDemuxer(std::unique_ptr<FileReader> reader) {
    return std::make_unique<WavDemuxer>(std::move(reader));
}

}  // namespace ac
