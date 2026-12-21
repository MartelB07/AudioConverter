// "Xiph lacing" packs several packets into one buffer: a count byte (n-1), the sizes of
// the first n-1 packets as runs of 255-terminated bytes, then the packet data. Matroska
// stores Vorbis setup headers this way, and our Ogg demuxer uses the same format.
#pragma once

#include <cstdint>
#include <vector>

#include "core/Types.h"

namespace ac {

inline std::vector<std::vector<uint8_t>> splitXiphLacing(const std::vector<uint8_t>& d) {
    std::vector<std::vector<uint8_t>> out;
    if (d.empty()) return out;
    size_t count = size_t(d[0]) + 1, pos = 1;
    std::vector<size_t> sizes;
    for (size_t i = 0; i + 1 < count; ++i) {
        size_t s = 0;
        for (;;) {
            if (pos >= d.size()) throw Error("damaged codec header (lacing)");
            uint8_t b = d[pos++];
            s += b;
            if (b < 255) break;
        }
        sizes.push_back(s);
    }
    for (size_t s : sizes) {
        if (pos + s > d.size()) throw Error("damaged codec header (lacing)");
        out.emplace_back(d.begin() + long(pos), d.begin() + long(pos + s));
        pos += s;
    }
    out.emplace_back(d.begin() + long(pos), d.end());
    return out;
}

inline std::vector<uint8_t> joinXiphLacing(const std::vector<std::vector<uint8_t>>& packets) {
    std::vector<uint8_t> d;
    if (packets.empty()) return d;
    d.push_back(uint8_t(packets.size() - 1));
    for (size_t i = 0; i + 1 < packets.size(); ++i) {
        size_t s = packets[i].size();
        while (s >= 255) {
            d.push_back(255);
            s -= 255;
        }
        d.push_back(uint8_t(s));
    }
    for (const auto& p : packets) d.insert(d.end(), p.begin(), p.end());
    return d;
}

// Ogg page CRC (polynomial 0x04C11DB7, no reflection). Defined in VorbisDecoder.cpp.
uint32_t oggCrc(const uint8_t* p, size_t n);

}  // namespace ac
