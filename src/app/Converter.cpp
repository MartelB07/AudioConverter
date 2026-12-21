#include "app/Converter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>

#include "core/Path.h"
#include "core/Types.h"
#include "decode/Decoder.h"
#include "demux/Demuxer.h"
#include "decode/aac/AacTables.h"
#include "dsp/ChannelMix.h"
#include "dsp/Resampler.h"
#include "encode/AudioSink.h"
#include "encode/aac/AacEncoder.h"
#include "encode/mp3/Mp3Encoder.h"
#include "mux/M4aWriter.h"

namespace ac {

const char* formatExtension(OutputFormat f) {
    switch (f) {
        case OutputFormat::Wav: return ".wav";
        case OutputFormat::Mp3: return ".mp3";
        case OutputFormat::M4a: return ".m4a";
    }
    return ".wav";
}

bool parseOutputFormat(const std::string& s, OutputFormat& out) {
    std::string v;
    for (char c : s) v += char(std::tolower(static_cast<unsigned char>(c)));
    if (!v.empty() && v[0] == '.') v.erase(0, 1);
    if (v == "wav" || v == "wave") out = OutputFormat::Wav;
    else if (v == "mp3") out = OutputFormat::Mp3;
    else if (v == "m4a" || v == "aac") out = OutputFormat::M4a;
    else return false;
    return true;
}


void validateOptions(const ConvertOptions& opt) {
    if (opt.channels != 0 && opt.channels != 1 && opt.channels != 2)
        throw Error("-c must be 1 (mono) or 2 (stereo)");
    if (opt.wavBits != 16 && opt.wavBits != 24 && opt.wavBits != 32)
        throw Error("--bits must be 16, 24 or 32");
    if (opt.sampleRate < 0 || (opt.sampleRate > 0 && opt.sampleRate < 4000) || opt.sampleRate > 384000)
        throw Error("-r must be a sample rate such as 44100 or 48000");
    if (opt.bitrateKbps < 0 || (opt.bitrateKbps > 0 && (opt.bitrateKbps < 8 || opt.bitrateKbps > 640)))
        throw Error("-b must be a bitrate in kb/s, such as 128, 192 or 320");
    if (opt.format == OutputFormat::Mp3 && opt.sampleRate && !Mp3Encoder::supportsRate(uint32_t(opt.sampleRate)))
        throw Error("MP3 files can use 32000, 44100 or 48000 Hz (-r)");
    if (opt.format == OutputFormat::M4a && opt.sampleRate && !AacEncoder::supportsRate(uint32_t(opt.sampleRate)))
        throw Error("M4A files can use 8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100 or 48000 Hz (-r)");
}

namespace {

std::string formatDuration(double sec) {
    if (sec <= 0) return "unknown";
    long ms = long(sec * 1000 + 0.5);
    char buf[32];
    std::snprintf(buf, sizeof buf, "%02ld:%02ld:%02ld.%03ld", ms / 3600000, (ms / 60000) % 60, (ms / 1000) % 60,
                  ms % 1000);
    return buf;
}

// Returns the container stream index of the requested audio track.
int pickAudioStream(const Demuxer& d, int track) {
    std::vector<int> audio;
    for (const auto& s : d.streams())
        if (s.type == StreamType::Audio) audio.push_back(s.index);
    if (audio.empty()) throw Error("this file has no audio track");
    if (track == 0) return audio[0];
    if (track < 1 || size_t(track) > audio.size())
        throw Error("there is no audio track " + std::to_string(track) + " (this file has " +
                    std::to_string(audio.size()) + ")");
    return audio[size_t(track - 1)];
}

// The rate an encoder will use for a source rate (same family where possible: 44.1k
// multiples stay in the 44.1k family, etc.).
uint32_t encoderRate(OutputFormat fmt, uint32_t r) {
    if (fmt == OutputFormat::Mp3) {
        if (Mp3Encoder::supportsRate(r)) return r;
        if (r % 11025 == 0) return 44100;
        if (r % 12000 == 0) return 48000;
        if (r % 8000 == 0) return 32000;
        return r < 38000 ? 32000 : r < 46000 ? 44100 : 48000;
    }
    if (AacEncoder::supportsRate(r)) return r;
    if (r > 48000) return r % 11025 == 0 ? 44100 : 48000;
    int idx = aac::samplingIndexForRate(r);
    return uint32_t(aac::kSampleRates[std::max(idx, 3)]);
}

int defaultBitrate(OutputFormat fmt, int channels) {
    if (fmt == OutputFormat::Mp3) return channels == 1 ? 128 : 192;
    return channels == 1 ? 96 : 192;
}

std::string replaceTemp(const std::filesystem::path& temp, const std::filesystem::path& output) {
    std::error_code ec;
    if (std::filesystem::exists(output, ec)) std::filesystem::remove(output, ec);
    std::filesystem::rename(temp, output, ec);
    if (ec) throw Error("could not save '" + pathToUtf8(output) + "': " + ec.message());
    return {};
}

// ---------- AAC -> M4A without re-encoding ----------
struct CannotRemux : std::exception {};

struct AdtsInfo {
    int profile, sfIndex, chanConfig, length, header;
    bool singleBlock;
};

bool parseAdtsHeader(const uint8_t* p, size_t n, AdtsInfo& h) {
    if (n < 7 || p[0] != 0xFF || (p[1] & 0xF6) != 0xF0) return false;
    h.profile = p[2] >> 6;
    h.sfIndex = (p[2] >> 2) & 15;
    h.chanConfig = ((p[2] & 1) << 2) | (p[3] >> 6);
    h.length = ((p[3] & 3) << 11) | (p[4] << 3) | (p[5] >> 5);
    h.header = (p[1] & 1) ? 7 : 9;
    h.singleBlock = (p[6] & 3) == 0;
    return h.sfIndex < 13 && h.length > h.header;
}

ConvertResult remuxAac(Demuxer& demux, const StreamInfo& s, const std::filesystem::path& temp,
                       const std::function<void(double)>& progress) {
    std::vector<uint8_t> asc = s.codecPrivate;
    const bool adtsStream = asc.empty();
    std::unique_ptr<M4aWriter> writer;
    uint32_t timescale = 0;
    int channels = 0;
    std::vector<uint8_t> buf;

    auto start = [&]() {
        if (asc.size() < 2) throw CannotRemux();
        int idx = ((asc[0] & 7) << 1) | (asc[1] >> 7);
        if (idx == 15) {
            if (asc.size() < 5) throw CannotRemux();
            timescale = (uint32_t(asc[1] & 0x7F) << 17) | (uint32_t(asc[2]) << 9) | (uint32_t(asc[3]) << 1) | (asc[4] >> 7);
            channels = (asc[4] >> 3) & 15;
        } else {
            if (idx >= 13) throw CannotRemux();
            timescale = uint32_t(aac::kSampleRates[idx]);
            channels = (asc[1] >> 3) & 15;
        }
        if (!channels) channels = s.channels ? s.channels : 2;
        writer = std::make_unique<M4aWriter>(temp, timescale, channels, asc, 0);
    };
    auto addAdtsFrame = [&](const uint8_t* p, const AdtsInfo& h) {
        if (!h.singleBlock) throw CannotRemux();
        if (!writer) {
            uint16_t v = uint16_t(((h.profile + 1) << 11) | (h.sfIndex << 7) | (h.chanConfig << 3));
            asc = {uint8_t(v >> 8), uint8_t(v)};
            start();
        }
        writer->addFrame(p + h.header, size_t(h.length - h.header));
    };
    auto drainAdts = [&](bool atEnd) {
        size_t pos = 0;
        while (buf.size() - pos >= 7) {
            AdtsInfo h;
            if (!parseAdtsHeader(&buf[pos], buf.size() - pos, h)) {
                ++pos;
                continue;
            }
            size_t end = pos + size_t(h.length);
            if (end > buf.size()) break;
            if (end + 2 <= buf.size() && !(buf[end] == 0xFF && (buf[end + 1] & 0xF6) == 0xF0)) {
                ++pos;
                continue;
            }
            if (end + 2 > buf.size() && !atEnd && end != buf.size()) break;
            addAdtsFrame(&buf[pos], h);
            pos = end;
        }
        buf.erase(buf.begin(), buf.begin() + long(pos));
    };

    if (!adtsStream) start();
    Packet pkt;
    double last = -1;
    double discardEnd = 0;  // Matroska DiscardPadding (end trim), carried into the edit list
    while (demux.readPacket(pkt)) {
        discardEnd += pkt.discardEnd;
        if (adtsStream) {
            buf.insert(buf.end(), pkt.data.begin(), pkt.data.end());
            drainAdts(false);
        } else {
            AdtsInfo h;
            if (parseAdtsHeader(pkt.data.data(), pkt.data.size(), h) && size_t(h.length) == pkt.data.size()) {
                if (!h.singleBlock) throw CannotRemux();
                writer->addFrame(pkt.data.data() + h.header, size_t(h.length - h.header));
            } else if (!pkt.data.empty()) {
                writer->addFrame(pkt.data.data(), pkt.data.size());
            }
        }
        if (progress) {
            double p = demux.progress();
            if (p - last >= 0.005) progress(last = p);
        }
    }
    if (adtsStream) drainAdts(true);
    if (!writer || writer->frames() == 0) throw Error("no AAC audio frames were found in this file");

    uint64_t priming = s.startTrim > 0 ? uint64_t(std::llround(s.startTrim * timescale)) : 0;
    uint64_t play = s.playDuration > 0 ? uint64_t(std::llround(s.playDuration * timescale)) : 0;
    if (!play && discardEnd > 0) {
        uint64_t total = writer->frames() * 1024, drop = uint64_t(std::llround(discardEnd * timescale));
        if (priming + drop < total) play = total - priming - drop;
    }
    writer->finish(priming, play);
    ConvertResult r;
    r.sampleRate = timescale;
    r.channels = uint16_t(channels);
    uint64_t total = writer->frames() * 1024;
    r.frames = play ? play : (total > priming ? total - priming : total);
    r.copied = true;
    r.truncated = demux.truncated();
    return r;
}

}  // namespace

ConvertResult convertFile(const std::filesystem::path& input, const std::filesystem::path& output,
                          const ConvertOptions& opt, const std::function<void(double)>& progress) {
    validateOptions(opt);

    std::filesystem::path temp = output;
    temp += ".partial";
    auto cleanupTemp = [&] {
        std::error_code ec;
        std::filesystem::remove(temp, ec);
    };

    // Fast path: AAC copied into M4A unchanged (no quality loss) when no change is requested.
    if (opt.format == OutputFormat::M4a && !opt.sampleRate && !opt.channels && !opt.bitrateKbps) {
        auto demux = openDemuxer(input);
        int idx = pickAudioStream(*demux, opt.track);
        StreamInfo s = demux->streams()[size_t(idx)];
        if (s.codec == CodecId::AAC) {
            demux->selectStream(idx);
            try {
                ConvertResult r = remuxAac(*demux, s, temp, progress);
                demux.reset();
                replaceTemp(temp, output);
                if (progress) progress(1.0);
                return r;
            } catch (const CannotRemux&) {
                cleanupTemp();  // fall through to re-encoding
            } catch (...) {
                cleanupTemp();
                throw;
            }
        }
    }

    auto demux = openDemuxer(input);
    int streamIndex = pickAudioStream(*demux, opt.track);
    const StreamInfo& stream = demux->streams()[size_t(streamIndex)];
    auto decoder = createDecoder(stream);
    demux->selectStream(streamIndex);

    std::unique_ptr<AudioSink> sink;
    std::unique_ptr<Resampler> resampler;
    ConvertResult result;
    std::vector<std::string> notes;

    try {
        Packet pkt;
        AudioBuffer decoded, mixed, resampled;
        bool rateChanged = false;
        uint32_t sourceRate = 0;
        int outCh = 0;
        const WavSampleFormat sf = opt.wavBits == 24   ? WavSampleFormat::Int24
                                   : opt.wavBits == 32 ? WavSampleFormat::Float32
                                                       : WavSampleFormat::Int16;

        // Gapless trimming signalled by the container, in frames (set at the first buffer,
        // once the decoder's real output rate is known).
        int64_t skipLeft = -1, keepLeft = -1;
        AudioBuffer trimmed;

        auto deliver = [&](const AudioBuffer& b) {
            if (b.frames() > 0) sink->write(b);
        };

        auto consume = [&](const AudioBuffer& in) {
            if (in.frames() == 0) return;
            if (skipLeft < 0) {
                skipLeft = stream.startTrim > 0 ? std::llround(stream.startTrim * in.sampleRate) : 0;
                keepLeft = stream.playDuration > 0 ? std::llround(stream.playDuration * in.sampleRate) : -1;
            }
            size_t from = 0, count = in.frames();
            if (skipLeft > 0) {
                from = size_t(std::min<int64_t>(skipLeft, int64_t(count)));
                skipLeft -= int64_t(from);
                count -= from;
            }
            if (keepLeft >= 0) {
                count = size_t(std::min<int64_t>(int64_t(count), keepLeft));
                keepLeft -= int64_t(count);
            }
            if (count == 0) return;
            const AudioBuffer* bufp = &in;
            if (from != 0 || count != in.frames()) {
                trimmed.sampleRate = in.sampleRate;
                trimmed.channels = in.channels;
                trimmed.channelMask = in.channelMask;
                trimmed.samples.assign(in.samples.begin() + long(from * in.channels),
                                       in.samples.begin() + long((from + count) * in.channels));
                bufp = &trimmed;
            }
            const AudioBuffer& buf = *bufp;

            if (!sink) {
                sourceRate = buf.sampleRate;
                outCh = opt.channels ? opt.channels : buf.channels;
                if (opt.format != OutputFormat::Wav && outCh > 2) {
                    outCh = 2;
                    notes.push_back("the " + std::to_string(buf.channels) +
                                    "-channel audio was mixed down to stereo (MP3 and M4A files here are mono or stereo; "
                                    "use -f wav to keep all channels)");
                }
                uint32_t want = opt.sampleRate ? uint32_t(opt.sampleRate) : sourceRate;
                uint32_t outRate = opt.format == OutputFormat::Wav ? want : encoderRate(opt.format, want);
                if (outRate != want)
                    notes.push_back("resampled from " + std::to_string(want) + " Hz to " + std::to_string(outRate) +
                                    " Hz, a rate " + (opt.format == OutputFormat::Mp3 ? "MP3" : "M4A") + " supports");
                if (outRate != sourceRate) resampler = std::make_unique<Resampler>(sourceRate, outRate, outCh);
                int kbps = opt.bitrateKbps ? opt.bitrateKbps : defaultBitrate(opt.format, outCh);
                switch (opt.format) {
                    case OutputFormat::Wav: {
                        uint32_t mask = 0;
                        if (outCh == buf.channels) mask = buf.channelMask ? buf.channelMask : stream.channelMask;
                        sink = createWavSink(temp, outRate, uint16_t(outCh), sf, mask);
                        break;
                    }
                    case OutputFormat::Mp3: sink = createMp3Sink(temp, outRate, uint16_t(outCh), kbps); break;
                    case OutputFormat::M4a: sink = createM4aSink(temp, outRate, uint16_t(outCh), kbps); break;
                }
                result.sampleRate = outRate;
                result.channels = uint16_t(outCh);
            }
            if (buf.sampleRate != sourceRate) rateChanged = true;  // processed as-is; reported as a warning

            const AudioBuffer* src = &buf;
            if (outCh != buf.channels) {
                remixChannels(buf, outCh, mixed);
                src = &mixed;
            }
            if (resampler) {
                resampler->process(*src, resampled);
                deliver(resampled);
            } else {
                deliver(*src);
            }
        };

        double lastReported = -1;
        while (demux->readPacket(pkt)) {
            decoder->decode(pkt, decoded);
            if (pkt.discardEnd > 0 && decoded.frames() > 0) {
                size_t drop = size_t(std::min<long long>(std::llround(pkt.discardEnd * decoded.sampleRate),
                                                         (long long)decoded.frames()));
                decoded.samples.resize((decoded.frames() - drop) * decoded.channels);
            }
            consume(decoded);
            if (progress) {
                double p = demux->progress();
                if (p - lastReported >= 0.005) {
                    progress(p);
                    lastReported = p;
                }
            }
        }
        decoder->flush(decoded);
        consume(decoded);

        if (!sink) throw Error("no audio could be decoded from this file");
        if (resampler) {
            resampler->flush(resampled);
            deliver(resampled);
        }
        sink->finish();
        result.frames = sink->framesWritten();
        result.bitrateKbps = sink->bitrateKbps();
        result.truncated = demux->truncated();
        result.warnings = decoder->warnings;
        result.warnings.insert(result.warnings.end(), notes.begin(), notes.end());
        if (rateChanged)
            result.warnings.push_back("the sample rate changes partway through the file; part of the audio may play at the wrong speed");
        sink.reset();
        demux.reset();  // close the input before touching files on disk
        replaceTemp(temp, output);
        if (progress) progress(1.0);
    } catch (...) {
        sink.reset();
        cleanupTemp();
        throw;
    }
    return result;
}


std::string describeFile(const std::filesystem::path& input) {
    auto demux = openDemuxer(input);
    std::ostringstream o;
    o << "File:      " << pathToUtf8(input.filename()) << "\n";
    o << "Container: " << demux->formatName() << "\n";
    o << "Duration:  " << formatDuration(demux->duration()) << "\n";
    o << "Streams:\n";
    int audioNo = 0;
    for (const auto& s : demux->streams()) {
        o << "  #" << s.index << "  " << streamTypeName(s.type);
        if (s.type == StreamType::Audio) {
            ++audioNo;
            o << " (track " << audioNo << ")  ";
            o << (s.codec == CodecId::Unknown ? "unknown codec" : codecName(s.codec));
            if (!s.codecTag.empty()) o << " [" << s.codecTag << "]";
            if (s.sampleRate) o << ", " << s.sampleRate << " Hz";
            if (s.channels) o << ", " << s.channels << " ch";
            if (s.bitrate) o << ", " << (s.bitrate + 500) / 1000 << " kb/s";
            if (!s.language.empty()) o << ", lang " << s.language;
            if (s.duration > 0) o << ", " << formatDuration(s.duration);
            try {
                createDecoder(s);
            } catch (const UnsupportedError&) {
                o << "  -- not supported";
            } catch (const Error&) {
                o << "  -- cannot be decoded";
            }
        } else if (!s.codecTag.empty()) {
            o << "  [" << s.codecTag << "]";
        }
        o << "\n";
    }
    if (audioNo == 0) o << "  (no audio tracks)\n";
    return o.str();
}

}  // namespace ac
