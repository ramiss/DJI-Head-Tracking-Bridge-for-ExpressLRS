// Read-only inspection of completed CRSF frames (pure C++).
// Updates per-direction counters, extracts the FC flight-mode string and
// detects CRSF baud-rate negotiation (which v1 does not follow).
#pragma once

#include <stdint.h>

#include "diag/live_status.h"
#include "htb_attr.h"

namespace htb {

struct BaudNegotiation {
    uint32_t proposals = 0;     // RX -> FC speed proposals
    uint32_t proposed_baud = 0;
    uint32_t responses = 0;     // FC -> RX speed responses
    bool last_accepted = false;
};

// Count a finished frame in `st`. `frame` points at the sync byte.
void countFrame(DirStats& st, const uint8_t* frame, bool crc_ok);

// Examine a CRC-valid frame for a speed proposal (RX->FC) or response (FC->RX).
// Returns true if it was one.
bool observeBaudNegotiation(BaudNegotiation& bn, const uint8_t* frame, int size);

// If the frame is a flight-mode frame, copy its NUL-terminated string into
// out (cap bytes, always terminated) and return true.
bool extractFlightMode(const uint8_t* frame, int size, char* out, int cap);

}  // namespace htb
