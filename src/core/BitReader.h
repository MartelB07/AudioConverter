// MSB-first bit reader over a memory buffer (used by codec bitstream parsers).
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "core/Types.h"

namespace ac {

class BitReader {
public:
    BitReader(const uint8_t* data, size_t size) : data_(data), size_(size), sizeBits_(size * 8) {}

    size_t position() const { return pos_; }
    size_t bitsLeft() const { return pos_ < sizeBits_ ? sizeBits_ - pos_ : 0; }
    const uint8_t* data() const { return data_; }

    // Returns the next n bits (0..32) without consuming them; bits past the end read as 0.
    uint32_t peek(int n) const {
        if (n == 0) return 0;
        size_t byte = pos_ >> 3;
        uint64_t v = 0;
        if (byte + 8 <= size_) {
            std::memcpy(&v, data_ + byte, 8);
            v = toBigEndian(v);
        } else {
            for (int i = 0; i < 8; ++i) v = (v << 8) | (byte + size_t(i) < size_ ? data_[byte + size_t(i)] : 0);
        }
        v <<= (pos_ & 7);
        return uint32_t(v >> (64 - n));
    }

    // Reads n bits (0..32), most significant bit first.
    uint32_t read(int n) {
        if (size_t(n) > bitsLeft()) throw Error("bitstream ended unexpectedly");
        uint32_t v = peek(n);
        pos_ += size_t(n);
        return v;
    }
    int32_t readSigned(int n) {  // two's complement
        if (n == 0) return 0;
        uint32_t v = read(n);
        if (n < 32 && (v & (1u << (n - 1)))) v |= ~((1u << n) - 1);
        return int32_t(v);
    }
    bool readBit() { return read(1) != 0; }
    void skip(size_t n) {
        if (n > bitsLeft()) throw Error("bitstream ended unexpectedly");
        pos_ += n;
    }
    void alignToByte() { pos_ = (pos_ + 7) & ~size_t(7); }

private:
    static uint64_t toBigEndian(uint64_t v) {
        if constexpr (std::endian::native == std::endian::little) {
#if defined(__GNUC__) || defined(__clang__)
            return __builtin_bswap64(v);
#else
            uint64_t r = 0;
            for (int i = 0; i < 8; ++i) r = (r << 8) | ((v >> (8 * i)) & 0xFF);
            return r;
#endif
        }
        return v;
    }

    const uint8_t* data_;
    size_t size_;
    size_t sizeBits_;
    size_t pos_ = 0;
};

}  // namespace ac
