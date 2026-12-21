// MPEG-1/2/2.5 Layer I/II/III decoder, using the vendored minimp3 (CC0).
#include <algorithm>
#include <cstring>

#include "decode/Decoder.h"

#define MINIMP3_IMPLEMENTATION
#define MINIMP3_FLOAT_OUTPUT
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "minimp3.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace ac {

namespace {

// minimp3 confirms a frame by checking that further frames follow it, so keep enough
// data buffered (unless the stream has ended).
constexpr size_t kMinBuffered = 16 * 1024;

class MpegAudioDecoder : public Decoder {
public:
    explicit MpegAudioDecoder(const StreamInfo&) { mp3dec_init(&dec_); }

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
    // Looks for a Xing/Info header in the first frame. If present, that frame is silent
    // metadata (dropped), and a LAME tag gives the encoder delay and end padding, which
    // are trimmed for gapless output (the same rule other players use: delay + 529).
    void checkInfoFrame() {
        const uint8_t* d = buf_.data();
        const size_t n = buf_.size();
        for (size_t i = 0; i + 4 <= n && i < 8192; ++i) {
            if (d[i] != 0xFF || (d[i + 1] & 0xE0) != 0xE0) continue;
            int ver = (d[i + 1] >> 3) & 3, layer = (d[i + 1] >> 1) & 3, rateIdx = (d[i + 2] >> 2) & 3;
            if (ver == 1 || layer != 1 || rateIdx == 3) continue;  // Layer III only
            bool mono = (d[i + 3] >> 6) == 3;
            size_t side = ver == 3 ? (mono ? 17 : 32) : (mono ? 9 : 17);
            size_t off = i + 4 + side;
            if (off + 8 > n) return;
            if (std::memcmp(d + off, "Xing", 4) != 0 && std::memcmp(d + off, "Info", 4) != 0) return;
            uint32_t flags = rd32be(d + off + 4);
            size_t p = off + 8;
            uint32_t frames = 0;
            if ((flags & 1) && p + 4 <= n) frames = rd32be(d + p), p += 4;
            if (flags & 2) p += 4;
            if (flags & 4) p += 100;
            if (flags & 8) p += 4;
            dropFirstFrame_ = true;
            if (p + 24 <= n) {  // LAME (or compatible) extension: delay/padding at byte 21
                int delay = (d[p + 21] << 4) | (d[p + 22] >> 4);
                int padding = ((d[p + 22] & 15) << 8) | d[p + 23];
                bool tagged = std::memcmp(d + p, "LAME", 4) == 0 || std::memcmp(d + p, "Lavc", 4) == 0 ||
                              std::memcmp(d + p, "Lavf", 4) == 0 || std::memcmp(d + p, "AudC", 4) == 0;
                if (tagged && delay < 4096) {
                    skip_ = delay + 529;
                    int spf = ver == 3 ? 1152 : 576;
                    if (frames) remaining_ = int64_t(frames) * spf - delay - padding;
                }
            }
            return;
        }
    }

    void run(AudioBuffer& out, bool atEnd) {
        if (!infoChecked_ && (buf_.size() >= 8192 || atEnd)) {
            checkInfoFrame();
            infoChecked_ = true;
        }
        size_t pos = 0;
        for (;;) {
            size_t avail = buf_.size() - pos;
            if (avail == 0 || (!atEnd && avail < kMinBuffered)) break;
            mp3dec_frame_info_t info{};
            int samples = mp3dec_decode_frame(&dec_, buf_.data() + pos, int(avail), pcm_, &info);
            if (info.frame_bytes == 0) {
                // Nothing decodable in what we have.
                if (atEnd) pos = buf_.size();
                else if (avail > 4 * kMinBuffered) pos = buf_.size() - kMinBuffered;  // drop junk
                break;
            }
            pos += size_t(info.frame_bytes);
            if (samples > 0) append(pcm_, samples, info.channels, uint32_t(info.hz), out);
        }
        buf_.erase(buf_.begin(), buf_.begin() + long(pos));
    }

    void append(const float* pcm, int frames, int ch, uint32_t hz, AudioBuffer& out) {
        if (dropFirstFrame_) {
            dropFirstFrame_ = false;
            return;
        }
        if (skip_ > 0) {
            int s = int(std::min<int64_t>(skip_, frames));
            skip_ -= s;
            pcm += size_t(s) * size_t(ch);
            frames -= s;
        }
        if (remaining_ >= 0) {
            frames = int(std::min<int64_t>(frames, remaining_));
            remaining_ -= frames;
        }
        if (frames <= 0) return;
        if (channels_ == 0) {
            channels_ = ch;
            rate_ = hz;
        }
        if (hz != rate_) warnOnce("the MP3 stream changes sample rate partway through; some audio may play at the wrong speed");
        out.sampleRate = rate_;
        out.channels = uint16_t(channels_);
        out.channelMask = 0;
        size_t base = out.samples.size();
        out.samples.resize(base + size_t(frames) * size_t(channels_));
        float* o = out.samples.data() + base;
        for (int i = 0; i < frames; ++i) {
            if (ch == channels_) {
                for (int c = 0; c < ch; ++c) o[i * ch + c] = pcm[i * ch + c];
            } else if (channels_ == 2) {  // mono frame in a stereo stream
                o[2 * i] = o[2 * i + 1] = pcm[i];
            } else {  // stereo frame in a mono stream
                o[i] = 0.5f * (pcm[2 * i] + pcm[2 * i + 1]);
            }
        }
    }

    mp3dec_t dec_;
    std::vector<uint8_t> buf_;
    float pcm_[MINIMP3_MAX_SAMPLES_PER_FRAME];
    int channels_ = 0;
    uint32_t rate_ = 0;
    bool infoChecked_ = false, dropFirstFrame_ = false;
    int64_t skip_ = 0, remaining_ = -1;
};

}  // namespace

std::unique_ptr<Decoder> createMpegAudioDecoder(const StreamInfo& stream) {
    return std::make_unique<MpegAudioDecoder>(stream);
}

}  // namespace ac
