// MSB-first bit writer (used by the MP3 and AAC encoders).
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ac {

class BitWriter {
public:
    void put(uint32_t value, int bits) {
        for (int i = bits - 1; i >= 0; --i) putBit((value >> i) & 1);
    }
    void putBit(uint32_t b) {
        if ((pos_ & 7) == 0) buf_.push_back(0);
        if (b) buf_.back() |= uint8_t(0x80 >> (pos_ & 7));
        ++pos_;
    }
    void alignToByte() { pos_ = (pos_ + 7) & ~size_t(7); }
    void clear() {
        buf_.clear();
        pos_ = 0;
    }
    size_t bits() const { return pos_; }
    size_t bytes() const { return (pos_ + 7) / 8; }
    const std::vector<uint8_t>& data() const { return buf_; }
    void append(const BitWriter& other) {
        const auto& d = other.data();
        for (size_t i = 0; i < other.bits(); ++i) putBit((d[i >> 3] >> (7 - (i & 7))) & 1);
    }

private:
    std::vector<uint8_t> buf_;
    size_t pos_ = 0;
};

}  // namespace ac
