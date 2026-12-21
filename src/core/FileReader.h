// Buffered random-access file reader with 64-bit offsets and endian helpers.
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace ac {

class FileReader {
public:
    explicit FileReader(const std::filesystem::path& path);

    uint64_t size() const { return size_; }
    uint64_t tell() const { return pos_; }
    void seek(uint64_t pos) { pos_ = pos; }
    void skip(uint64_t n) { pos_ += n; }
    bool atEnd() const { return pos_ >= size_; }

    // Reads up to n bytes; returns how many were read (less only at end of file).
    size_t readSome(void* dst, size_t n);
    // Reads exactly n bytes or throws.
    void read(void* dst, size_t n);
    std::vector<uint8_t> bytes(size_t n);

    uint8_t u8();
    uint16_t u16le();
    uint16_t u16be();
    uint32_t u24be();
    uint32_t u32le();
    uint32_t u32be();
    uint64_t u64le();
    uint64_t u64be();
    uint32_t fourccBE() { return u32be(); }  // e.g. "moov" as big-endian int

private:
    void fill();

    std::ifstream file_;
    uint64_t size_ = 0;
    uint64_t pos_ = 0;
    std::vector<uint8_t> buf_;
    uint64_t bufStart_ = 0;
    size_t bufLen_ = 0;
};

}  // namespace ac
