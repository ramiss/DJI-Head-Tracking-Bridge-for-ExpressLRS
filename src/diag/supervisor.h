// Core-0 supervisor: restarts the chip if the core-1 bridge loop stalls.
//
// A stall is counted from the supervisor's own 5 ms ticks, with each tick
// contributing at most 10 ms. If core 0 itself is frozen (e.g. both cores are
// held during an SPI-flash operation) that time is therefore not mistaken for
// a core-1 hang. While a FlashGuard is alive the limit is relaxed to 500 ms.
#pragma once

#include <stdint.h>

namespace htb {
namespace supervisor {

constexpr uint32_t kStallLimitMs = 50;
constexpr uint32_t kStallLimitFlashMs = 500;

void start();

// Explicit form for operations spanning callbacks (OTA upload).
void flashBegin();
void flashEnd();

struct FlashGuard {
    FlashGuard();
    ~FlashGuard();
};

// Shared arm latch (set by the Wi-Fi manager from WifiPolicy) so that
// passthrough/save/OTA refusals also cover "link lost while armed".
void setArmedLatched(bool v);
bool armedLatched();

uint32_t maxObservedStallMs();

}  // namespace supervisor
}  // namespace htb
