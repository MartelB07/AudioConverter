// MPEG-1 Layer III encoder tables (data in Mp3Tables.cpp).
#pragma once

#include <cstdint>

namespace ac::mp3 {

// Huffman table for value pairs (x, y), each 0..xlen-1; index = x * xlen + y.
struct PairTable {
    const uint32_t* codes;
    const uint8_t* lens;
    int xlen;
};

// Tables 0..15 (tables 0, 4 and 14 are unused/empty and have xlen 0).
extern const PairTable kPairTables[16];
// Codes shared by tables 16-23 (kTable16) and 24-31 (kTable24); they differ only in linbits.
extern const PairTable kTable16;
extern const PairTable kTable24;
// Count1 table A (table 32): index = v*8 + w*4 + x*2 + y. Table B (33) is 4-bit ~index.
extern const uint32_t* const kQuadCodesA;
extern const uint8_t* const kQuadLensA;

// Polyphase analysis window C[i] (ISO 11172-3 table C.1).
extern const double kAnalysisWindow[512];

}  // namespace ac::mp3
