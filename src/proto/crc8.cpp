#include "proto/crc8.h"

namespace htb {

namespace {
// Table generator evaluated at compile time.
struct Table {
    uint8_t v[256];
};
constexpr Table makeTable(uint8_t poly) {
    Table t{};
    for (int i = 0; i < 256; i++) {
        uint8_t c = (uint8_t)i;
        for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1);
        t.v[i] = c;
    }
    return t;
}
constexpr Table kD5 = makeTable(0xD5);
constexpr Table kBA = makeTable(0xBA);
}  // namespace

// Explicit arrays (DRAM) so the core-1 path never reads flash rodata.
HTB_DRAM const uint8_t kCrc8D5Table[256] = {
#define R(i) kD5.v[i]
#define R8(i) R(i), R(i + 1), R(i + 2), R(i + 3), R(i + 4), R(i + 5), R(i + 6), R(i + 7)
#define R64(i) R8(i), R8(i + 8), R8(i + 16), R8(i + 24), R8(i + 32), R8(i + 40), R8(i + 48), R8(i + 56)
    R64(0), R64(64), R64(128), R64(192)
#undef R
};

HTB_DRAM const uint8_t kCrc8BATable[256] = {
#define R(i) kBA.v[i]
    R64(0), R64(64), R64(128), R64(192)
#undef R
#undef R8
#undef R64
};

uint8_t crc8_d5(const uint8_t* data, size_t len, uint8_t crc) {
    for (size_t i = 0; i < len; i++) crc = kCrc8D5Table[crc ^ data[i]];
    return crc;
}

uint8_t crc8_ba(const uint8_t* data, size_t len, uint8_t crc) {
    for (size_t i = 0; i < len; i++) crc = kCrc8BATable[crc ^ data[i]];
    return crc;
}

}  // namespace htb
