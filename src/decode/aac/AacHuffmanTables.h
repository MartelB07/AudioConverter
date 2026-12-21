// AAC Huffman codebooks (data in AacHuffmanTables.cpp).
#pragma once

#include <cstdint>

namespace ac::aac {

struct HuffTable {
    const uint32_t* codes;
    const uint8_t* lens;
    int count;
};

// Spectral codebooks 1..11 at index 0..10. Codeword index order follows the ISO tables:
//  books 1,2: signed quads   index = 27(w+1) + 9(x+1) + 3(y+1) + (z+1)
//  books 3,4: unsigned quads index = 27w + 9x + 3y + z
//  books 5,6: signed pairs   index = 9(y+4) + (z+4)
//  books 7,8: unsigned pairs index = 8y + z
//  books 9,10: unsigned pairs index = 13y + z
//  book 11: unsigned pairs with escape, index = 17y + z
extern const HuffTable kSpectrumBooks[11];

// Scalefactor codebook: index - 60 is the scalefactor delta.
extern const HuffTable kScalefactorBook;

}  // namespace ac::aac
