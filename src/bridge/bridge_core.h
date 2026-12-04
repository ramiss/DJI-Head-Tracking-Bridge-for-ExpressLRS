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

// Called once from setup() (core 1 context, before Wi-Fi). Configures the
// UARTs and starts the bridge task pinned to core 1 at max priority.
void start(const Config& initial);

// Core 0: publish a validated config. Blocks (<= timeout) until core 1 has
// adopted the previous publish. Returns false on timeout.
bool publishConfig(const Config& c, uint32_t timeout_ms = 250);

bool readSnapshot(LiveSnapshot& out);
const LatencyHist& latencyHist();  // racy-but-word-atomic read

void requestRecenter();
void requestRecenterClear();
void requestStatsReset();

// Passthrough. enterPassthrough() is acknowledged by core 1 (bridge stopped).
bool enterPassthrough(uint32_t baud, uint32_t timeout_ms = 200);
void setPassthroughBaud(uint32_t baud);
bool passthroughActive();
PtRing& ptToReceiver();    // core 0 producer (USB -> RX), core 1 consumer
PtRing& ptFromReceiver();  // core 1 producer (RX -> USB), core 0 consumer

// Core-1 liveness for the supervisor.
uint32_t heartbeat();
bool started();

// Current arm/link view (from the latest snapshot), for core-0 policy.
struct ArmView {
    bool link_up;
    bool armed;
};
ArmView armView();

}  // namespace bridge
}  // namespace htb
