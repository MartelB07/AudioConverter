#include "core/FileReader.h"

#include <algorithm>
#include <cstring>

#include "core/Path.h"
#include "core/Types.h"

namespace ac {

FileReader::FileReader(const std::filesystem::path& path) : buf_(64 * 1024) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec))
        throw Error("cannot open '" + pathToUtf8(path) + "': file not found");
    file_.open(path, std::ios::binary);
    if (!file_) throw Error("cannot open '" + pathToUtf8(path) + "'");
    size_ = std::filesystem::file_size(path, ec);
    if (ec) throw Error("cannot read size of '" + pathToUtf8(path) + "'");
}

void FileReader::fill() {
    bufStart_ = pos_;
    bufLen_ = 0;
    if (pos_ >= size_) return;
    file_.clear();
    file_.seekg(std::streamoff(pos_));
    file_.read(reinterpret_cast<char*>(buf_.data()), std::streamsize(buf_.size()));
    bufLen_ = size_t(file_.gcount());
}

size_t FileReader::readSome(void* dst, size_t n) {
    auto* out = static_cast<uint8_t*>(dst);
    size_t total = 0;
    while (n > 0) {
        if (pos_ < bufStart_ || pos_ >= bufStart_ + bufLen_) {
            if (n >= buf_.size()) {
                // Large read: bypass the buffer.
                if (pos_ >= size_) break;
                file_.clear();
                file_.seekg(std::streamoff(pos_));
                file_.read(reinterpret_cast<char*>(out), std::streamsize(n));
                size_t got = size_t(file_.gcount());
                pos_ += got;
                total += got;
                break;
            }
            fill();
            if (bufLen_ == 0) break;
        }
        size_t off = size_t(pos_ - bufStart_);
        size_t k = std::min(n, bufLen_ - off);
        std::memcpy(out, buf_.data() + off, k);
        pos_ += k;
        out += k;
        n -= k;
        total += k;
    }
    return total;
}

void FileReader::read(void* dst, size_t n) {
    if (readSome(dst, n) != n) throw Error("unexpected end of file (the file may be truncated or damaged)");
}

std::vector<uint8_t> FileReader::bytes(size_t n) {
    if (n > size_ || pos_ + n > size_) throw Error("unexpected end of file (the file may be truncated or damaged)");
    std::vector<uint8_t> v(n);
    read(v.data(), n);
    return v;
}

uint8_t FileReader::u8() {
    uint8_t b;
    read(&b, 1);
    return b;
}
uint16_t FileReader::u16le() {
    uint8_t b[2];
    read(b, 2);
    return rd16le(b);
}
uint16_t FileReader::u16be() {
    uint8_t b[2];
    read(b, 2);
    return rd16be(b);
}
uint32_t FileReader::u24be() {
    uint8_t b[3];
    read(b, 3);
    return rd24be(b);
}
uint32_t FileReader::u32le() {
    uint8_t b[4];
    read(b, 4);
    return rd32le(b);
}
uint32_t FileReader::u32be() {
    uint8_t b[4];
    read(b, 4);
    return rd32be(b);
}
uint64_t FileReader::u64le() {
    uint8_t b[8];
    read(b, 8);
    return rd64le(b);
}
uint64_t FileReader::u64be() {
    uint8_t b[8];
    read(b, 8);
    return rd64be(b);
}

}  // namespace ac
