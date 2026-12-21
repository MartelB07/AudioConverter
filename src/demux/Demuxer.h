// Container parsing: finds the streams in a file and yields packets for one audio stream.
#pragma once

#include <filesystem>
#include <memory>
#include <vector>

#include "core/FileReader.h"
#include "core/Types.h"

namespace ac {

class Demuxer {
public:
    virtual ~Demuxer() = default;

    virtual const char* formatName() const = 0;
    const std::vector<StreamInfo>& streams() const { return streams_; }
    double duration() const { return duration_; }

    // Chooses which stream readPacket() returns data for. Must be an audio stream.
    virtual void selectStream(int index) { selected_ = index; }
    int selectedStream() const { return selected_; }

    // Reads the next packet of the selected stream. Returns false at end of stream.
    virtual bool readPacket(Packet& pkt) = 0;

    // Fraction of the input processed so far, 0..1.
    virtual double progress() const = 0;

    // True if the file ended before the container said it would.
    bool truncated() const { return truncated_; }

protected:
    std::vector<StreamInfo> streams_;
    double duration_ = 0;
    int selected_ = -1;
    bool truncated_ = false;
};

// Detects the container from its leading bytes (not the file extension) and opens it.
// Throws UnsupportedError for recognised-but-unsupported containers, Error otherwise.
std::unique_ptr<Demuxer> openDemuxer(const std::filesystem::path& path);

// Individual demuxers (used by openDemuxer).
std::unique_ptr<Demuxer> createWavDemuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createAviDemuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createMp4Demuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createMkvDemuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createTsDemuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createFlvDemuxer(std::unique_ptr<FileReader> reader);
std::unique_ptr<Demuxer> createOggDemuxer(std::unique_ptr<FileReader> reader);
// Raw .aac/.mp3/.flac; returns nullptr if the data is not one of those.
std::unique_ptr<Demuxer> createElementaryDemuxer(std::unique_ptr<FileReader> reader);

}  // namespace ac
