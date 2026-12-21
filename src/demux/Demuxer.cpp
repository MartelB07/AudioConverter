#include "demux/Demuxer.h"

#include <cstring>

#include "core/Path.h"

namespace ac {

namespace {

bool startsWith(const uint8_t* p, size_t n, const char* magic, size_t m) { return n >= m && std::memcmp(p, magic, m) == 0; }
bool startsWith(const uint8_t* p, size_t n, const char* magic) { return startsWith(p, n, magic, std::strlen(magic)); }

bool isMp4BoxType(const uint8_t* t) {
    static const char* kTypes[] = {"ftyp", "moov", "mdat", "free", "skip", "wide", "pnot", "uuid", "styp", "sidx", "moof"};
    for (const char* k : kTypes)
        if (std::memcmp(t, k, 4) == 0) return true;
    return false;
}

bool isTs(const uint8_t* h, size_t n) {
    for (size_t size : {188u, 192u, 204u})
        for (size_t prefix : {0u, 4u}) {
            if (prefix && size != 192) continue;
            if (n < prefix + 2 * size + 1) continue;
            if (h[prefix] == 0x47 && h[prefix + size] == 0x47 && h[prefix + 2 * size] == 0x47) return true;
        }
    return false;
}


}  // namespace

std::unique_ptr<Demuxer> openDemuxer(const std::filesystem::path& path) {
    auto reader = std::make_unique<FileReader>(path);
    if (reader->size() == 0) throw Error("'" + pathToUtf8(path) + "' is empty");

    uint8_t h[1024] = {};
    size_t n = reader->readSome(h, sizeof h);
    reader->seek(0);

    if ((startsWith(h, n, "RIFF") || startsWith(h, n, "RF64") || startsWith(h, n, "BW64")) && n >= 12) {
        if (std::memcmp(h + 8, "WAVE", 4) == 0) return createWavDemuxer(std::move(reader));
        if (std::memcmp(h + 8, "AVI ", 4) == 0) return createAviDemuxer(std::move(reader));
    }
    if (n >= 8 && isMp4BoxType(h + 4)) return createMp4Demuxer(std::move(reader));
    if (startsWith(h, n, "\x1A\x45\xDF\xA3", 4)) return createMkvDemuxer(std::move(reader));
    if (startsWith(h, n, "FLV\x01", 4)) return createFlvDemuxer(std::move(reader));
    if (startsWith(h, n, "OggS")) return createOggDemuxer(std::move(reader));
    if (isTs(h, n)) return createTsDemuxer(std::move(reader));

    if (startsWith(h, n, "\x00\x00\x01\xBA", 4))
        throw UnsupportedError("MPEG program stream files (.mpg/.vob, e.g. DVDs) are not supported");
    if (startsWith(h, n, "\x30\x26\xB2\x75\x8E\x66\xCF\x11", 8))
        throw UnsupportedError("Windows Media (.wmv/.wma/.asf) files are not supported");
    if (startsWith(h, n, ".RMF")) throw UnsupportedError("RealMedia files are not supported");

    if (auto raw = createElementaryDemuxer(std::move(reader))) return raw;

    throw Error("'" + pathToUtf8(path) + "' is not a recognised video or audio file");
}

}  // namespace ac
