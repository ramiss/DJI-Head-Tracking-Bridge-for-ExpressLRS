// Core-1 bridge: public interface used by core 0.
//
// Cross-core rules:
//  * Config: core 0 publishes a new immutable Config into a double buffer and
//    bumps a generation; core 1 adopts it between frames and acknowledges.
//    Core 0 never writes the buffer core 1 may still be using.
//  * Live data: core 1 publishes a LiveSnapshot through a seqlock (~100 Hz).
//  * Commands: generation counters written by core 0, consumed by core 1.
//  * No read-modify-write atomics anywhere (see seqlock.h).
#pragma once

#include <stdint.h>

#include "bridge/spsc_ring.h"
#include "config/config_model.h"
#include "diag/latency_hist.h"
#include "diag/live_status.h"

namespace htb {
namespace bridge {

constexpr size_t kPtRingSize = 8192;
using PtRing = SpscRing<kPtRingSize>;

// Hardware backstop for core 1: the chip's RTC watchdog, fed only by the
// bridge loop. If core 1 stops running, or faults and the core-0 supervisor
// does not restart the chip, the RTC watchdog resets the whole chip by itself.
// No help from core 0 needed. Call first thing in setup() (on core 1): it
// starts with the long timeout to cover boot. Then the bridge loop switches to
// kRwdtRunMs.
constexpr uint32_t kRwdtRunMs = 500;    // normal running
constexpr uint32_t kRwdtLongMs = 8000;  // boot, and while core 0 writes flash (core 1 is parked)
void armBootWatchdog();
// Core 0, around flash writes (nests). on=true waits (bounded) until core 1
// has switched the RTC watchdog to the long timeout.
void watchdogLong(bool on);
// Bench test: core 1 keeps forwarding but stops feeding the RTC watchdog. The
// chip must reset after ~kRwdtRunMs with reason "watchdog". Refuse while armed.
void requestWatchdogSelfTest();

// Called once from setup() (core 1 context, before Wi-Fi). Configures the
// UARTs and starts the bridge task pinned to core 1 at max priority.
// safe_mode: head tracking forced off (pure transparent pipe).
void start(const Config& initial, bool safe_mode);

// Core 0: publish a validated config. Blocks (<= timeout) until core 1 has
// adopted the previous publish. Returns false on timeout.
bool publishConfig(const Config& c, uint32_t timeout_ms = 250);

bool readSnapshot(LiveSnapshot& out);
const LatencyHist& latencyHist();  // racy-but-word-atomic read

void requestRecenter();
void requestRecenterClear();
void requestStatsReset();
// Bench fault injection. stall=false: core 1 raises Reason::SelfTest (FC
// output silenced, restart). stall=true: core 1 freezes for 300 ms so the
// supervisor's stall watchdog fires. Caller must refuse while armed.
void requestSelfTest(bool stall);

// Passthrough. enterPassthrough() is acknowledged by core 1 (bridge stopped).
bool enterPassthrough(uint32_t baud, uint32_t timeout_ms = 200);
void setPassthroughBaud(uint32_t baud);
bool passthroughActive();
PtRing& ptToReceiver();    // core 0 producer (USB -> RX), core 1 consumer
PtRing& ptFromReceiver();  // core 1 producer (RX -> USB), core 0 consumer

// Core-1 liveness for the supervisor.
uint32_t heartbeat();
bool started();

// Non-zero (htb::Reason) once core 1 has detected a fault. The FC output is
// already silenced at that point; the supervisor restarts the chip.
uint32_t faultCode();

// Disconnects the FC TX pad from the UART and drives it idle-high: the FC
// receives nothing and enters RX failsafe. Any core, any time; irreversible
// until restart.
void silenceFcOutput();

// Current arm/link view (from the latest snapshot), for core-0 policy.
struct ArmView {
    bool link_up;
    bool armed;
};
ArmView armView();

}  // namespace bridge
}  // namespace htb
