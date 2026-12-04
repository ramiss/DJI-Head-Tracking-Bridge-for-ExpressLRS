#include "proto/crsf.h"

#include <string.h>

#include "proto/crc8.h"

namespace htb {
namespace crsf {

HTB_IRAM void unpackChannels(const uint8_t* p, uint16_t out[16]) {
    uint32_t acc = 0;
    int bits = 0;
    int idx = 0;
    for (int ch = 0; ch < 16; ch++) {
        while (bits < 11) {
            acc |= (uint32_t)p[idx++] << bits;
            bits += 8;
        }
        out[ch] = acc & 0x7FF;
        acc >>= 11;
        bits -= 11;
    }
}

void packChannels(const uint16_t in[16], uint8_t p[22]) {
    uint32_t acc = 0;
    int bits = 0;
    int idx = 0;
    for (int ch = 0; ch < 16; ch++) {
        acc |= (uint32_t)(in[ch] & 0x7FF) << bits;
        bits += 11;
        while (bits >= 8) {
            p[idx++] = (uint8_t)acc;
            acc >>= 8;
            bits -= 8;
        }
    }
}

HTB_IRAM void patchClear(PatchTable& t) {
    memset(t.mask, 0, sizeof(t.mask));
    memset(t.val, 0, sizeof(t.val));
    t.any = false;
}

HTB_IRAM void patchSetChannel(PatchTable& t, int ch, uint16_t value) {
    if (ch < 0 || ch > 15) return;
    value &= 0x7FF;
    int bit = ch * 11;
    for (int k = 0; k < 11; k++, bit++) {
        int byte = bit >> 3;
        uint8_t m = (uint8_t)(1u << (bit & 7));
        t.mask[byte] |= m;
        if (value & (1u << k))
            t.val[byte] |= m;
        else
            t.val[byte] &= (uint8_t)~m;
    }
    t.any = true;
}

size_t buildRcFrame(uint8_t addr, const uint16_t ch[16], uint8_t out[RC_FRAME_LEN]) {
    out[0] = addr;
    out[1] = RC_LEN_BYTE;
    out[2] = TYPE_RC_CHANNELS_PACKED;
    packChannels(ch, out + 3);
    out[RC_FRAME_LEN - 1] = crc8_d5(out + 2, RC_PAYLOAD_LEN + 1);
    return RC_FRAME_LEN;
}

}  // namespace crsf
}  // namespace htb
