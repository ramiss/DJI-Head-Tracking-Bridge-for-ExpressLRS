// CRC-8 implementations used by CRSF.
//   - DVB-S2 (poly 0xD5, init 0): frame CRC over type + payload.
//   - poly 0xBA (init 0): inner CRC of CRSF command frames (type 0x32).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "htb_attr.h"

namespace htb {

extern const uint8_t kCrc8D5Table[256];
extern const uint8_t kCrc8BATable[256];

static inline HTB_IRAM uint8_t crc8_d5_update(uint8_t crc, uint8_t b) {
    return kCrc8D5Table[crc ^ b];
}

uint8_t crc8_d5(const uint8_t* data, size_t len, uint8_t init = 0);
uint8_t crc8_ba(const uint8_t* data, size_t len, uint8_t init = 0);

}  // namespace htb
