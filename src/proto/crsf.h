// CRSF protocol constants and helpers (pure C++).
//
// Frame: [addr/sync][len][type][payload...][crc8]
//   len = bytes of type + payload + crc (2..62), total frame <= 64 bytes.
//   crc = CRC-8/DVB-S2 (poly 0xD5) over type + payload.
// Constants verified against Betaflight src/main/rx/crsf_protocol.h.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "htb_attr.h"

namespace htb {
namespace crsf {

constexpr uint8_t ADDR_BROADCAST = 0x00;
constexpr uint8_t ADDR_FLIGHT_CONTROLLER = 0xC8;  // also the sync byte
constexpr uint8_t ADDR_RADIO_TRANSMITTER = 0xEA;
constexpr uint8_t ADDR_CRSF_RECEIVER = 0xEC;
constexpr uint8_t ADDR_CRSF_TRANSMITTER = 0xEE;

constexpr uint8_t TYPE_GPS = 0x02;
constexpr uint8_t TYPE_VARIO = 0x07;
constexpr uint8_t TYPE_BATTERY = 0x08;
constexpr uint8_t TYPE_BARO_ALT = 0x09;
constexpr uint8_t TYPE_HEARTBEAT = 0x0B;
constexpr uint8_t TYPE_LINK_STATISTICS = 0x14;
constexpr uint8_t TYPE_RC_CHANNELS_PACKED = 0x16;
constexpr uint8_t TYPE_SUBSET_RC_CHANNELS = 0x17;
constexpr uint8_t TYPE_LINK_STATISTICS_RX = 0x1C;
constexpr uint8_t TYPE_LINK_STATISTICS_TX = 0x1D;
constexpr uint8_t TYPE_ATTITUDE = 0x1E;
constexpr uint8_t TYPE_FLIGHT_MODE = 0x21;
constexpr uint8_t TYPE_DEVICE_PING = 0x28;
constexpr uint8_t TYPE_DEVICE_INFO = 0x29;
constexpr uint8_t TYPE_PARAM_ENTRY = 0x2B;
constexpr uint8_t TYPE_PARAM_READ = 0x2C;
constexpr uint8_t TYPE_PARAM_WRITE = 0x2D;
constexpr uint8_t TYPE_COMMAND = 0x32;
constexpr uint8_t TYPE_MSP_REQ = 0x7A;
constexpr uint8_t TYPE_MSP_RESP = 0x7B;
constexpr uint8_t TYPE_MSP_WRITE = 0x7C;
constexpr uint8_t TYPE_DISPLAYPORT = 0x7D;

// Command frame (0x32) sub-commands used for baud negotiation.
constexpr uint8_t CMD_GENERAL = 0x0A;
constexpr uint8_t CMD_GENERAL_SPEED_PROPOSAL = 0x70;  // RX -> FC
constexpr uint8_t CMD_GENERAL_SPEED_RESPONSE = 0x71;  // FC -> RX

constexpr int FRAME_SIZE_MAX = 64;
constexpr int LEN_MIN = 2;   // type + crc
constexpr int LEN_MAX = 62;  // FRAME_SIZE_MAX - addr - len

constexpr int RC_PAYLOAD_LEN = 22;           // 16 x 11 bit
constexpr uint8_t RC_LEN_BYTE = 0x18;        // type + 22 + crc = 24
constexpr int RC_FRAME_LEN = RC_PAYLOAD_LEN + 4;  // 26 bytes total

constexpr uint16_t CH_MIN = 172;    //  988 us
constexpr uint16_t CH_MID = 992;    // 1500 us
constexpr uint16_t CH_MAX = 1811;   // 2012 us

// Frame-start bytes accepted by the bridge parser.
static inline HTB_IRAM bool isSyncByte(uint8_t b) {
    return b == 0xC8 || b == 0xEA || b == 0xEC || b == 0xEE;
}

// 11-bit packing, little-endian bit order (shared with SBUS).
void unpackChannels(const uint8_t* payload22, uint16_t out[16]);
void packChannels(const uint16_t in[16], uint8_t payload22[22]);

// Per-byte patch tables for a set of target channels:
//   out[i] = (in[i] & ~mask[i]) | val[i]
struct PatchTable {
    uint8_t mask[RC_PAYLOAD_LEN];
    uint8_t val[RC_PAYLOAD_LEN];
    bool any;  // false = nothing to patch (transparent)
};
void patchClear(PatchTable& t);
// ch is 0-based (0..15), value is 11-bit raw.
void patchSetChannel(PatchTable& t, int ch, uint16_t value);

// Scaling: us = 1500 + (v - 992) * 5/8
static inline float rawToUs(uint16_t v) { return 1500.0f + ((float)v - 992.0f) * 0.625f; }
static inline HTB_IRAM uint16_t usToRaw(float us) {
    float v = (us - 1500.0f) * 1.6f + 992.0f;
    if (!(v >= 0.0f)) v = 0.0f;  // also catches NaN
    if (v > 2047.0f) v = 2047.0f;
    return (uint16_t)(v + 0.5f);
}

// Builds a complete RC frame (used by tests and the reference path).
size_t buildRcFrame(uint8_t addr, const uint16_t ch[16], uint8_t out[RC_FRAME_LEN]);

}  // namespace crsf
}  // namespace htb
