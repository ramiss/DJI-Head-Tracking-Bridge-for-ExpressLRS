// Live telemetry snapshot published by core 1 (seqlock) and read by core 0
// for the web UI / CLI. Plain POD, size multiple of 4.
#pragma once

#include <stdint.h>

#include "htb_attr.h"

namespace htb {

// Frame types tracked individually in per-direction counters.
constexpr int kNumTrackedTypes = 16;
extern const uint8_t kTrackedTypes[kNumTrackedTypes];
int trackedTypeIndex(uint8_t type);  // -1 -> "other"
const char* frameTypeName(uint8_t type);

struct DirStats {
    uint32_t bytes;
    uint32_t frames_ok;      // CRC-valid frames
    uint32_t crc_errors;     // complete frames with bad CRC
    uint32_t type_counts[kNumTrackedTypes];
    uint32_t other_types;
    uint32_t uart_overrun;   // RX FIFO overflow events
    uint32_t uart_frame_err;
    uint32_t uart_parity_err;
    uint32_t tx_drops;       // bytes dropped because TX could not keep up
};

enum AxisState : uint8_t {
    AXIS_STATE_LIVE = 0,
    AXIS_STATE_PARKED = 1,     // disable switch / ramping to park
    AXIS_STATE_SBUS_LOST = 2,  // holding or parked because SBUS is lost
    AXIS_STATE_DISABLED = 3,   // axis disabled or HT master off
    AXIS_STATE_NO_TARGET = 4,  // no CRSF target channel configured
};

struct AxisLive {
    uint16_t out_us;   // value injected into CRSF
    uint16_t live_us;  // un-parked pipeline output
    uint16_t in_us;    // SBUS source value
    uint8_t state;     // AxisState
    uint8_t blend_pct; // 0 = live, 100 = parked
    float n_rc;        // recenter offset
    // Edge hold / flip diagnostics (see ht/edge_hold.h)
    int8_t hold;          // +1 held at top edge, -1 at bottom, 0 not held
    uint8_t trace_n;      // valid entries in trace
    uint16_t flips;       // flips detected since boot
    uint16_t big_steps;   // frame-to-frame steps > 300 us since boot
    uint16_t max_step_us; // largest frame-to-frame step since boot
    uint16_t trace[8];    // SBUS us: 3 frames before the latest big step, the step, 4 after
};

struct LatencyStats {
    // Spec metric: input last byte (CRC) read -> corresponding output byte
    // written to TX FIFO, per RC frame, in CPU cycles.
    uint32_t count;
    uint32_t min_cyc;
    uint32_t max_cyc;
    uint32_t sum_lo;   // 64-bit sum split for word-wise seqlock copy
    uint32_t sum_hi;
    // Worst byte in the RC frame (first byte in store-and-forward mode).
    uint32_t worst_max_cyc;
    uint32_t worst_sum_lo;
    uint32_t worst_sum_hi;
};

struct LiveSnapshot {
    uint32_t publish_count;
    uint32_t uptime_ms;
    uint32_t boot_to_bridge_us;
    uint32_t loop_iterations;

    // Channel values, raw 11-bit CRSF/SBUS scale.
    uint16_t rc_in[16];   // last CRC-valid RC frame from ELRS
    uint16_t rc_out[16];  // as sent to FC (patched)
    uint16_t sbus[16];
    uint32_t rc_frames_valid;
    uint32_t rc_last_age_ms;   // since last valid RC frame (0xFFFFFFFF = never)
    uint32_t sbus_frames;
    uint32_t sbus_frame_lost_flags;
    uint32_t sbus_failsafe_flags;
    uint32_t sbus_resyncs;
    uint32_t sbus_last_age_ms;
    uint8_t sbus_flags;        // last frame flags byte
    uint8_t link_up;
    uint8_t armed;             // combined
    uint8_t armed_switch;
    uint8_t fm_armed_hint;     // 1 = FC flight mode says armed (no '*')
    uint8_t sw_recenter_active;
    uint8_t sw_disable_active;
    uint8_t passthrough;       // 1 = active
    uint8_t fm_learned;        // 1 = FC has shown a recognised disarm marker (hint usable)
    char flight_mode[16];      // last FC flight mode string
    uint32_t fm_age_ms;

    AxisLive axis[3];

    DirStats rx2fc;
    DirStats fc2rx;
    uint32_t sbus_uart_frame_err;
    uint32_t sbus_uart_parity_err;
    uint32_t sbus_uart_overrun;

    LatencyStats latency;

    // CRSF baud negotiation detection.
    uint32_t baud_proposals;     // RX -> FC proposals seen
    uint32_t baud_proposed;      // last proposed baud
    uint32_t baud_fc_responses;  // FC -> RX responses seen
    uint8_t baud_fc_accepted;    // last FC response accepted (1) or rejected (0)
    uint8_t bridge_mode;         // 0 cut-through, 1 store-and-forward
    uint8_t ht_enabled;
    uint8_t fault_code;          // htb::Reason; non-zero = FC output silenced, restart pending

    uint32_t pt_baud;            // passthrough UART baud
    uint32_t pt_bytes_to_rx;
    uint32_t pt_bytes_from_rx;
    uint32_t pt_last_to_rx_ms;   // uptime_ms of the last host->receiver byte (or PT entry)
    uint32_t pt_rx_drops;        // receiver->USB bytes dropped (host not reading)
    uint32_t pt_rx_overruns;     // UART1 RX FIFO overflows while in passthrough
    uint32_t cfg_generation;     // adopted config generation

    // RC frames forwarded to the FC: longest gap between consecutive RC frames,
    // and how many gaps exceeded 50 / 100 ms (Betaflight declares RX loss at ~100 ms).
    uint32_t rc_gap_max_us;
    uint32_t rc_gaps_over_50ms;
    uint32_t rc_gaps_over_100ms;

    uint8_t safe_mode;           // 1 = HT forced off after repeated fault restarts
    uint8_t sbus_fast;           // actual SBUS speed: 1 = 200000, 0 = 100000 (auto-detected)
    uint8_t sbus_locked;         // 1 = speed confirmed by valid frames
    uint8_t ht_frozen;           // 1 = yaw/roll frozen (pitch beyond its input limits)
    uint32_t sbus_baud_switches; // auto-detection speed changes since boot
};

static_assert(sizeof(LiveSnapshot) % 4 == 0, "LiveSnapshot must be word sized");

// Latency histogram: bucket width 0.25 us (60 cycles @240 MHz) up to 128 us.
constexpr int kLatBuckets = 512;
constexpr uint32_t kLatBucketCycles = 60;

}  // namespace htb
