// Table-driven Huffman (variable-length code) decoder for arbitrary, non-canonical codes.
// Two-level lookup: a root table indexed by the next `rootBits` bits, with sub-tables
// for longer codes.
#pragma once

#include <cstdint>
#include <map>
#include <vector>

#include "core/BitReader.h"

namespace ac {

class Vlc {
public:
    Vlc() = default;
    Vlc(const uint32_t* codes, const uint8_t* lens, int count, int rootBits = 9) { build(codes, lens, count, rootBits); }

    void build(const uint32_t* codes, const uint8_t* lens, int count, int rootBits = 9) {
        root_ = rootBits;
        t_.assign(size_t(1) << root_, Entry{0, 0});
        std::map<uint32_t, int> subBits;  // prefix -> sub-table size in bits
        for (int i = 0; i < count; ++i) {
            int len = lens[i];
            uint32_t code = codes[i];
            if (len <= root_) {
                uint32_t first = code << (root_ - len), n = 1u << (root_ - len);
                for (uint32_t j = 0; j < n; ++j) t_[first + j] = Entry{i, int8_t(len)};
            } else {
                uint32_t prefix = code >> (len - root_);
                int& b = subBits[prefix];
                if (len - root_ > b) b = len - root_;
            }
        }
        for (auto& [prefix, bits] : subBits) {
            int offset = int(t_.size());
            t_[prefix] = Entry{offset, int8_t(-bits)};
            t_.resize(t_.size() + (size_t(1) << bits), Entry{0, 0});
        }
        for (int i = 0; i < count; ++i) {
            int len = lens[i];
            if (len <= root_) continue;
            uint32_t code = codes[i];
            uint32_t prefix = code >> (len - root_);
            int extra = len - root_;
            const Entry& head = t_[prefix];
            int sub = -head.len;
            uint32_t suffix = code & ((1u << extra) - 1);
            uint32_t first = suffix << (sub - extra), n = 1u << (sub - extra);
            for (uint32_t j = 0; j < n; ++j) t_[size_t(head.value) + first + j] = Entry{i, int8_t(extra)};
        }
    }

    // Returns the index of the decoded code. Throws Error on an invalid code.
    int decode(BitReader& br) const {
        Entry e = t_[br.peek(root_)];
        if (e.len > 0) {
            br.skip(size_t(e.len));
            return e.value;
        }
        if (e.len < 0) {
            int sub = -e.len;
            br.skip(size_t(root_));
            Entry e2 = t_[size_t(e.value) + br.peek(sub)];
            if (e2.len > 0) {
                br.skip(size_t(e2.len));
                return e2.value;
            }
        }
        throw Error("invalid Huffman code in bitstream");
    }

private:
    struct Entry {
        int32_t value;  // symbol index, or sub-table offset when len < 0
        int8_t len;     // > 0: code length (in this level); < 0: -(sub-table bits); 0: invalid
    };
    std::vector<Entry> t_;
    int root_ = 9;
};

}  // namespace ac
