// SBUS frame parser (pure C++).
//
// Frame (25 bytes): 0x0F, 22 data bytes (16 x 11 bit, CRSF-identical
// packing), flags, footer.
//   flags bit0 = ch17 (digital), bit1 = ch18, bit2 = frame lost, bit3 = failsafe
//   footer: 0x00, or SBUS2-style with low nibble 0x4 (0x04/0x14/0x24/0x34).
#pragma once

#include <stdint.h>

#include "htb_attr.h"

namespace htb {

namespace sbus {
constexpr uint8_t HEADER = 0x0F;
constexpr int FRAME_LEN = 25;
constexpr uint8_t FLAG_CH17 = 0x01;
constexpr uint8_t FLAG_CH18 = 0x02;
constexpr uint8_t FLAG_FRAME_LOST = 0x04;
constexpr uint8_t FLAG_FAILSAFE = 0x08;

static inline HTB_IRAM bool isValidFooter(uint8_t b) { return b == 0x00 || (b & 0x0F) == 0x04; }
}  // namespace sbus

struct SbusFrame {
    uint16_t ch[16];
    uint8_t flags;
    uint8_t footer;
};

class SbusParser {
   public:
    // Feed one byte. `gap_before` = caller observed an idle gap on the line
    // before this byte (inter-frame gap hint); a partial frame is discarded.
    // Returns true when a complete, valid frame is available via frame().
    bool feed(uint8_t b, bool gap_before);

    const SbusFrame& frame() const { return frame_; }
    void reset() { n_ = 0; }

    uint32_t frames = 0;        // valid frames decoded
    uint32_t resyncs = 0;       // bad footer -> rescanned for header
    uint32_t gap_discards = 0;  // partial frames dropped on idle gap
    uint32_t junk_bytes = 0;    // bytes discarded while hunting for header

   private:
    void rescan();
    uint8_t buf_[sbus::FRAME_LEN];
    int n_ = 0;
    SbusFrame frame_{};
};

}  // namespace htb
