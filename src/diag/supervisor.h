// Core-0 supervisor and the single place the chip is restarted from.
//
// Watchdog duties (5 ms period, highest priority on core 0):
//  * Core-1 stall: the bridge heartbeat must advance. A stall is counted from
//    the supervisor's own ticks, each contributing at most 10 ms, so a frozen
//    core 0 (e.g. both cores held during an SPI-flash operation) is not
//    mistaken for a core-1 hang. Limit 50 ms (500 ms while a FlashGuard is
//    alive) -> silence the FC output, restart.
//  * Core-1 fault: the bridge has already silenced the FC output -> restart.
//  * Receiver passthrough: USB pump stalled for 1 s -> restart; no
//    host->receiver data for 10 min -> restart (leaves passthrough).
//
// Every restart goes through restart(why): it records the reason in RTC
// memory, silences the FC output, and a shutdown handler holds the FC pad
// high across the reset so the FC keeps seeing silence until the bridge is
// running again. After kSafeModeAfter consecutive fault restarts the next
// boot is in safe mode (head tracking forced off).
#pragma once

#include <stdint.h>

#include "diag/fault.h"

namespace htb {
namespace supervisor {

constexpr uint32_t kStallLimitMs = 50;
constexpr uint32_t kStallLimitFlashMs = 500;

// Call first thing in setup(), before bridge::start().
BootInfo bootInit();
BootInfo bootInfo();

void start();

// Records `why`, silences the FC output and restarts. Never returns.
[[noreturn]] void restart(Reason why);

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
