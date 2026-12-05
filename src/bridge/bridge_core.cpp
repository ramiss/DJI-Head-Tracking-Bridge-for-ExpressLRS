// Core-1 bridge loop.
//
// One task pinned to core 1 at max priority busy-polls the three UART FIFOs
// through the low-level HAL. No IDF UART driver/ISR is installed for these
// ports. No heap, no logging, no blocking calls on this path; the loop and
// everything it calls is IRAM/DRAM resident (HTB_IRAM / HTB_DRAM).
//
// NOTE (documented in README/BENCH_TEST): an SPI-flash write on core 0 (NVS
// save, OTA, PHY calibration data at Wi-Fi start) makes ESP-IDF park core 1 in
// an IRAM spin loop for the duration of the flash operation, regardless of
// IRAM placement. Saves and OTA are therefore only allowed while disarmed.
//
// FAULTS: if a self-check fails, core 1 disconnects the FC TX pin from the
// UART (pin held at idle-high = no frames at all, exactly like an ELRS
// receiver that stopped sending), stops forwarding, and publishes the fault
// code. The core-0 supervisor then restarts the chip. Checks:
//   * a byte to the FC would have to be dropped (TX queue overflow)
//   * cut-through emitted != 1 byte per input byte
//   * RX->FC byte accounting: bytes in != bytes out + bytes held
//   * FC TX queue not draining for kFcTxStallUs
//   * head-tracking output non-finite or outside its configured limits
//   * adopted config fails runtimeGuardsOk()
#include "bridge/bridge_core.h"

#include <Arduino.h>
#include <atomic>

#include "board_pins.h"
#include "bridge/crsf_engine.h"
#include "bridge/frame_observer.h"
#include "bridge/sbus_autobaud.h"
#include "diag/fault.h"
#include "diag/seqlock.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_cpu.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "hal/gpio_ll.h"
#include "hal/uart_ll.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "ht/arm_state.h"
#include "ht/ht_processor.h"
#include "proto/crsf.h"
#include "proto/sbus.h"

namespace htb {
namespace bridge {

namespace {

// ---------------------------------------------------------------------------
// Hardware handles
uart_dev_t* const U_RX = UART_LL_GET_HW(UART_NUM_RX_SIDE);  // ELRS receiver
uart_dev_t* const U_FC = UART_LL_GET_HW(UART_NUM_FC_SIDE);  // flight controller
uart_dev_t* const U_SB = UART_LL_GET_HW(UART_NUM_SBUS);     // SBUS in

constexpr uint32_t kUartErrMask = UART_INTR_RXFIFO_OVF | UART_INTR_FRAM_ERR | UART_INTR_PARITY_ERR;
constexpr uint32_t kFcTxStallUs = 20000;  // queued bytes for the FC not moving

// ---------------------------------------------------------------------------
// Cross-core shared state (internal RAM .bss)
Config g_cfg_buf[2];
std::atomic<uint32_t> g_pub_gen{0};
std::atomic<uint32_t> g_pub_idx{0};
std::atomic<uint32_t> g_ack_gen{0};

std::atomic<uint32_t> g_req_recenter{0};
std::atomic<uint32_t> g_req_clear{0};
std::atomic<uint32_t> g_req_reset{0};
std::atomic<uint32_t> g_req_selftest{0};
std::atomic<uint32_t> g_selftest_stall{0};  // 0 = fault, 1 = stall

std::atomic<uint32_t> g_pt_req{0};
std::atomic<uint32_t> g_pt_req_baud{0};
std::atomic<uint32_t> g_pt_baud{0};
std::atomic<uint32_t> g_pt_baud_gen{0};
std::atomic<uint32_t> g_pt_active{0};

std::atomic<uint32_t> g_heartbeat{0};
std::atomic<uint32_t> g_started{0};
std::atomic<uint32_t> g_fault{0};  // htb::Reason, written once by core 1

// RTC watchdog. Only core 1 touches its registers (after armBootWatchdog()).
std::atomic<uint32_t> g_wdt_long_req{0};      // core 0: number of open flash-write guards
std::atomic<uint32_t> g_wdt_long_applied{0};  // core 1: 1 = long timeout in effect
std::atomic<uint32_t> g_wdt_selftest{0};      // 1 = stop feeding (bench test)

SeqLock<LiveSnapshot> g_snap;
LatencyHist g_hist;
PtRing g_pt_to_rx;
PtRing g_pt_from_rx;

// ---------------------------------------------------------------------------
// Core-1 private state (internal RAM .bss)
struct TxQueue {
    static constexpr uint32_t N = 512;
    uint8_t b[N];
    uint32_t h = 0, t = 0;
    HTB_IRAM bool empty() const { return h == t; }
};

struct Core1 {
    const Config* cfg = nullptr;
    uint32_t cfg_gen = 0;
    uint32_t applied_baud = 0;
    int applied_sbus_fast = -1;  // config's SBUS start speed last applied

    RcPatchEngine eng;
    CrsfFramer tlm;
    SbusParser sbus;
    HtProcessor ht;
    ArmTracker arm;
    crsf::PatchTable patch;
    BaudNegotiation bn;

    TxQueue q_fc;  // -> FC (RC)
    TxQueue q_rx;  // -> receiver (telemetry)

    // time
    uint32_t cpu_mhz = 240;
    uint32_t last_cc = 0;
    uint32_t cc_acc = 0;
    uint32_t us_acc = 0;
    uint32_t now_us = 0;
    uint32_t now_ms = 0;

    // gap detection
    uint32_t rx_last_us = 0, fc_last_us = 0, sb_last_us = 0;
    uint32_t crsf_gap_us = 200;
    uint32_t sbus_gap_us = 500;
    bool sb_gap = false;
    SbusAutoBaud sb_auto;      // actual SBUS speed (auto-detected)
    uint32_t sb_activity = 0;  // SBUS bytes + UART error events (detection input)

    // latency
    uint32_t frame_t0 = 0;
    uint32_t ct_worst = 0;
    uint64_t lat_sum = 0;
    uint64_t worst_sum = 0;

    uint16_t rc_in[16] = {0};
    uint32_t last_sbus_frame_ms = 0;  // ms clock: the us clock wraps every ~71.6 min
    bool sbus_any = false;

    // periodic
    uint32_t last_ht_us = 0;
    uint32_t last_pub_us = 0;
    uint32_t err_div = 0;

    // command generations seen
    // RTC watchdog
    bool rwdt_on = false;
    bool rwdt_long = false;
    uint32_t slow_hz = 136000;

    uint32_t seen_recenter = 0, seen_clear = 0, seen_reset = 0, seen_pt = 0, seen_pt_baud = 0, seen_selftest = 0;
    bool pt = false;

    // safety
    bool safe_mode = false;   // HT forced off (repeated fault restarts)
    bool faulted = false;     // FC output silenced, waiting for the restart
    uint32_t pipe_in = 0;     // RX->FC bytes read (wrapping)
    uint32_t pipe_out = 0;    // RX->FC bytes handed to the FC writer (wrapping)
    uint32_t fc_q_tail = 0;   // last seen FC queue tail, for TX stall detection
    uint32_t fc_q_move_us = 0;

    // RC frame gap statistics (towards the FC)
    uint32_t last_rc_out_us = 0;
    uint32_t last_rc_out_ms = 0;  // to saturate gaps longer than the us clock's wrap
    bool have_rc_out = false;

    LiveSnapshot work;
};

Core1 c1;

// ---------------------------------------------------------------------------
static inline HTB_IRAM uint32_t cc() { return (uint32_t)esp_cpu_get_cycle_count(); }

static inline HTB_IRAM void tick() {
    uint32_t c = cc();
    c1.cc_acc += c - c1.last_cc;
    c1.last_cc = c;
    if (c1.cc_acc >= c1.cpu_mhz) {
        uint32_t us = c1.cc_acc / c1.cpu_mhz;
        c1.cc_acc -= us * c1.cpu_mhz;
        c1.now_us += us;
        c1.us_acc += us;
        if (c1.us_acc >= 1000) {
            uint32_t ms = c1.us_acc / 1000;
            c1.us_acc -= ms * 1000;
            c1.now_ms += ms;
        }
    }
}

// ---------------------------------------------------------------------------
// RTC watchdog (hardware backstop, resets the whole chip on expiry).
wdt_hal_context_t g_rwdt;

static HTB_IRAM void rwdtSetTimeout(uint32_t ms) {
    const uint32_t ticks = (uint32_t)((uint64_t)ms * c1.slow_hz / 1000u);
    wdt_hal_write_protect_disable(&g_rwdt);
    wdt_hal_config_stage(&g_rwdt, WDT_STAGE0, ticks, WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_feed(&g_rwdt);
    wdt_hal_write_protect_enable(&g_rwdt);
}

// Bridge loop, about every millisecond. Not called once faulted: if the
// supervisor does not restart the chip, the watchdog does.
static HTB_IRAM void rwdtService() {
    if (!c1.rwdt_on || g_wdt_selftest.load(std::memory_order_relaxed)) return;
    const bool want_long = g_wdt_long_req.load(std::memory_order_acquire) != 0;
    if (want_long != c1.rwdt_long) {
        rwdtSetTimeout(want_long ? kRwdtLongMs : kRwdtRunMs);  // also feeds
        c1.rwdt_long = want_long;
        g_wdt_long_applied.store(want_long ? 1 : 0, std::memory_order_release);
        return;
    }
    wdt_hal_write_protect_disable(&g_rwdt);
    wdt_hal_feed(&g_rwdt);
    wdt_hal_write_protect_enable(&g_rwdt);
}

// Returns false if bytes had to be dropped.
static HTB_IRAM bool qPush(TxQueue& q, const uint8_t* d, uint32_t n, uint32_t& drops) {
    for (uint32_t i = 0; i < n; i++) {
        if (q.h - q.t >= TxQueue::N) {
            drops += n - i;
            return false;
        }
        q.b[q.h++ & (TxQueue::N - 1)] = d[i];
    }
    return true;
}

static HTB_IRAM void qDrain(uart_dev_t* hw, TxQueue& q) {
    while (!q.empty()) {
        uint32_t room = uart_ll_get_txfifo_len(hw);
        if (room == 0) return;
        uint8_t tmp[32];
        uint32_t n = 0;
        while (n < room && n < sizeof(tmp) && !q.empty()) tmp[n++] = q.b[q.t++ & (TxQueue::N - 1)];
        uart_ll_write_txfifo(hw, tmp, n);
    }
}

// Write bytes to a UART, keeping order with anything already queued.
// Returns false if bytes had to be dropped.
static HTB_IRAM bool writeOut(uart_dev_t* hw, TxQueue& q, const uint8_t* d, uint32_t n, uint32_t& drops) {
    if (n == 0) return true;
    if (q.empty()) {
        uint32_t room = uart_ll_get_txfifo_len(hw);
        uint32_t k = n < room ? n : room;
        if (k) uart_ll_write_txfifo(hw, d, k);
        d += k;
        n -= k;
    }
    return n ? qPush(q, d, n, drops) : true;
}

// ---------------------------------------------------------------------------
// FC output kill switch. Routes the FC TX pad from the UART to the plain GPIO
// output register, driven high (UART idle level). Whatever the UART does
// afterwards never reaches the FC. Safe to call from either core, any time.
HTB_IRAM void silenceFcPin() {
    gpio_ll_set_level(&GPIO, PIN_FC_CRSF_OUT, 1);
    esp_rom_gpio_connect_out_signal(PIN_FC_CRSF_OUT, SIG_GPIO_OUT_IDX, false, false);
    gpio_ll_output_enable(&GPIO, PIN_FC_CRSF_OUT);
}

static void publish();  // attribute on the definition only

static HTB_IRAM void enterFault(Reason why) {
    if (c1.faulted) return;
    silenceFcPin();  // first: nothing else may reach the FC
    c1.faulted = true;
    c1.q_fc.h = c1.q_fc.t = 0;
    c1.q_rx.h = c1.q_rx.t = 0;
    c1.work.fault_code = (uint8_t)why;
    g_fault.store((uint32_t)why, std::memory_order_release);
    publish();
}

// ---------------------------------------------------------------------------
static void uartSetup(uart_port_t num, int tx, int rx, uint32_t baud, uart_parity_t parity,
                      uart_stop_bits_t stop, bool invert_rx) {
    uart_config_t c = {};
    c.baud_rate = (int)baud;
    c.data_bits = UART_DATA_8_BITS;
    c.parity = parity;
    c.stop_bits = stop;
    c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    c.rx_flow_ctrl_thresh = 0;
    c.source_clk = UART_SCLK_DEFAULT;
    uart_param_config(num, &c);
    uart_set_pin(num, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_set_line_inverse(num, invert_rx ? UART_SIGNAL_RXD_INV : 0);
    uart_dev_t* hw = UART_LL_GET_HW(num);
    uart_ll_disable_intr_mask(hw, UART_LL_INTR_MASK);
    uart_ll_clr_intsts_mask(hw, UART_LL_INTR_MASK);
    uart_ll_rxfifo_rst(hw);
    uart_ll_txfifo_rst(hw);
}

static uint32_t sbusBaud(bool fast) { return fast ? 200000 : 100000; }

// Switch the SBUS UART speed (auto-detection or config). Drops any partial frame.
static void applySbusBaud(bool fast) {
    uart_set_baudrate((uart_port_t)UART_NUM_SBUS, sbusBaud(fast));
    uart_ll_rxfifo_rst(U_SB);
    c1.sbus.reset();
    c1.sb_gap = true;
    c1.sbus_gap_us = fast ? 300 : 500;
}

// Called only between frames.
static void applyUartConfig(const Config& c) {
    if (c.crsf_baud != c1.applied_baud && !c1.pt) {
        uart_set_baudrate((uart_port_t)UART_NUM_RX_SIDE, c.crsf_baud);
        uart_set_baudrate((uart_port_t)UART_NUM_FC_SIDE, c.crsf_baud);
        c1.applied_baud = c.crsf_baud;
        c1.q_fc.h = c1.q_fc.t = 0;
        c1.q_rx.h = c1.q_rx.t = 0;
    }
    // The configured SBUS speed is where auto-detection starts; detection may
    // change the actual speed later. Only a config change restarts it.
    int fast = c.sbus_fast ? 1 : 0;
    if (fast != c1.applied_sbus_fast) {
        c1.applied_sbus_fast = fast;
        c1.sb_auto.start(c.sbus_fast, c1.now_ms);
        applySbusBaud(c.sbus_fast);
    }
    // Inter-frame gap thresholds: ~8 byte times (min 50 us) for CRSF, a few
    // byte times for SBUS (frames are >= 4 ms apart).
    uint32_t byte_us = 10u * 1000000u / c.crsf_baud + 1;
    c1.crsf_gap_us = byte_us * 8 < 50 ? 50 : byte_us * 8;
}

static HTB_IRAM void adoptConfigIfIdle() {
    uint32_t gen = g_pub_gen.load(std::memory_order_acquire);
    if (gen == c1.cfg_gen) return;
    if (!c1.eng.idle() || !c1.tlm.idle()) return;  // only between frames
    uint32_t idx = g_pub_idx.load(std::memory_order_relaxed);
    c1.cfg = &g_cfg_buf[idx];
    c1.ht.setConfig(c1.cfg);
    c1.eng.setMode(c1.cfg->bridge_mode == BridgeMode::StoreForward ? EngineMode::StoreForward
                                                                     : EngineMode::CutThrough);
    applyUartConfig(*c1.cfg);
    c1.cfg_gen = gen;
    c1.work.cfg_generation = gen;
    c1.work.bridge_mode = (uint8_t)c1.cfg->bridge_mode;
    c1.work.ht_enabled = (c1.cfg->ht_enabled && !c1.safe_mode) ? 1 : 0;
    g_ack_gen.store(gen, std::memory_order_release);
    if (!runtimeGuardsOk(*c1.cfg)) enterFault(Reason::ConfigGuard);
}

// ---------------------------------------------------------------------------
// Every value about to be injected must be finite and inside the axis's own
// output limits (NaN fails every comparison, so it is caught too).
static HTB_IRAM bool htOutputsSane() {
    const Config& c = *c1.cfg;
    for (int i = 0; i < kNumAxes; i++) {
        const AxisCfg& a = c.axis[i];
        if (a.target_crsf_ch < 1 || a.target_crsf_ch > kNumChannels) continue;
        float v = c1.ht.outUs(i);
        if (!(v >= (float)a.out_min - 1.0f && v <= (float)a.out_max + 1.0f)) return false;
    }
    return true;
}

static HTB_IRAM void htRefresh() {
    c1.arm.update(c1.now_ms, c1.cfg->arm_use_fm_hint);
    c1.ht.update(c1.now_us);
    if (c1.safe_mode || !c1.cfg->ht_enabled) {
        crsf::patchClear(c1.patch);  // transparent pipe
        return;
    }
    if (!htOutputsSane()) {
        crsf::patchClear(c1.patch);
        enterFault(Reason::HtInvalid);
        return;
    }
    c1.ht.buildPatch(c1.patch);
}

static HTB_IRAM void onValidRcFrame() {
    crsf::unpackChannels(c1.eng.lastRcIn(), c1.rc_in);
    c1.ht.onRcFrame(c1.rc_in);
    c1.arm.onRcFrame(switchActive(c1.cfg->sw_arm, c1.rc_in), c1.now_ms);
    htRefresh();  // switch changes take effect for the next frame
}

static HTB_IRAM void rxToFc() {
    uint32_t n = uart_ll_get_rxfifo_len(U_RX);
    if (n == 0) {
        if (!c1.eng.idle() && (c1.now_us - c1.rx_last_us) > c1.crsf_gap_us) {
            uint8_t out[RcPatchEngine::kMaxOut];
            int k = c1.eng.abort(out);  // store-and-forward flushes held bytes unmodified
            c1.pipe_out += (uint32_t)k;
            if (!writeOut(U_FC, c1.q_fc, out, (uint32_t)k, c1.work.rx2fc.tx_drops))
                return enterFault(Reason::FcTxOverflow);
        }
        return;
    }
    uint8_t in[32];
    if (n > sizeof(in)) n = sizeof(in);
    uart_ll_read_rxfifo(U_RX, in, n);
    const uint32_t t_read = cc();
    c1.rx_last_us = c1.now_us;
    c1.work.rx2fc.bytes += n;
    c1.pipe_in += n;

    const bool saf = c1.eng.mode() == EngineMode::StoreForward;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t out[RcPatchEngine::kMaxOut];
        RcPatchEngine::Result r = c1.eng.feed(in[i], out);
        if (r.frame_started) {
            c1.frame_t0 = t_read;
            c1.ct_worst = 0;
        }
        // Cut-through must emit exactly one byte per input byte.
        if ((!saf && r.n_out != 1) || r.n_out > RcPatchEngine::kMaxOut) return enterFault(Reason::PipeInvariant);
        c1.pipe_out += r.n_out;
        if (!writeOut(U_FC, c1.q_fc, out, r.n_out, c1.work.rx2fc.tx_drops))
            return enterFault(Reason::FcTxOverflow);
        const uint32_t t_w = cc();
        if (!saf && r.n_out) {
            uint32_t d = t_w - t_read;
            if (d > c1.ct_worst) c1.ct_worst = d;
        }
        if (!r.frame_done) continue;

        const CrsfFramer& f = c1.eng.framer();
        countFrame(c1.work.rx2fc, f.frame(), r.crc_ok);
        if (r.is_rc) {
            if (c1.have_rc_out) {
                const uint32_t gap = (c1.now_ms - c1.last_rc_out_ms) >= 4000000u ? 0xFFFFFFFFu
                                                                                 : c1.now_us - c1.last_rc_out_us;
                if (gap > c1.work.rc_gap_max_us) c1.work.rc_gap_max_us = gap;
                if (gap > 50000) c1.work.rc_gaps_over_50ms++;
                if (gap > 100000) c1.work.rc_gaps_over_100ms++;
            }
            c1.last_rc_out_us = c1.now_us;
            c1.last_rc_out_ms = c1.now_ms;
            c1.have_rc_out = true;
            // Added latency: input last (CRC) byte read -> corresponding output byte written.
            uint32_t lat = t_w - t_read;
            uint32_t worst = saf ? (t_w - c1.frame_t0) : c1.ct_worst;
            LatencyStats& L = c1.work.latency;
            L.count++;
            if (L.count == 1 || lat < L.min_cyc) L.min_cyc = lat;
            if (lat > L.max_cyc) L.max_cyc = lat;
            if (worst > L.worst_max_cyc) L.worst_max_cyc = worst;
            c1.lat_sum += lat;
            c1.worst_sum += worst;
            g_hist.add(lat);
            if (r.crc_ok) {
                onValidRcFrame();
                if (c1.faulted) return;
            }
        } else if (r.crc_ok && f.type() == crsf::TYPE_COMMAND) {
            observeBaudNegotiation(c1.bn, f.frame(), f.frameSize());
        }
    }
    // Every byte read is either out or (store-and-forward only) held back.
    if (c1.pipe_in - c1.pipe_out != (uint32_t)c1.eng.held()) enterFault(Reason::PipeInvariant);
}

// The FC TX queue only fills when the UART is not draining. If queued bytes
// have not moved for kFcTxStallUs the FC path is broken: fail safe.
static HTB_IRAM void checkFcTxProgress() {
    if (c1.q_fc.empty() || c1.q_fc.t != c1.fc_q_tail) {
        c1.fc_q_tail = c1.q_fc.t;
        c1.fc_q_move_us = c1.now_us;
        return;
    }
    if ((c1.now_us - c1.fc_q_move_us) > kFcTxStallUs) enterFault(Reason::FcTxStall);
}

static HTB_IRAM void fcToRx() {
    uint32_t n = uart_ll_get_rxfifo_len(U_FC);
    if (n == 0) {
        if (!c1.tlm.idle() && (c1.now_us - c1.fc_last_us) > c1.crsf_gap_us) c1.tlm.reset();
        return;
    }
    uint8_t in[32];
    if (n > sizeof(in)) n = sizeof(in);
    uart_ll_read_rxfifo(U_FC, in, n);
    // Telemetry is a pure byte pipe: forward first, then observe.
    writeOut(U_RX, c1.q_rx, in, n, c1.work.fc2rx.tx_drops);
    c1.fc_last_us = c1.now_us;
    c1.work.fc2rx.bytes += n;
    for (uint32_t i = 0; i < n; i++) {
        CrsfFramer::Event e = c1.tlm.feed(in[i]);
        if (!e.completed) continue;
        countFrame(c1.work.fc2rx, c1.tlm.frame(), e.crc_ok);
        if (!e.crc_ok) continue;
        if (c1.tlm.type() == crsf::TYPE_FLIGHT_MODE) {
            if (extractFlightMode(c1.tlm.frame(), c1.tlm.frameSize(), c1.work.flight_mode,
                                  sizeof(c1.work.flight_mode)))
                c1.arm.onFlightMode(c1.work.flight_mode, c1.now_ms);
        } else if (c1.tlm.type() == crsf::TYPE_COMMAND) {
            observeBaudNegotiation(c1.bn, c1.tlm.frame(), c1.tlm.frameSize());
        }
    }
}

static HTB_IRAM void sbusIn() {
    uint32_t n = uart_ll_get_rxfifo_len(U_SB);
    if (n == 0) {
        if ((c1.now_us - c1.sb_last_us) > c1.sbus_gap_us) c1.sb_gap = true;
        return;
    }
    uint8_t in[32];
    if (n > sizeof(in)) n = sizeof(in);
    uart_ll_read_rxfifo(U_SB, in, n);
    c1.sb_last_us = c1.now_us;
    c1.sb_activity += n;
    for (uint32_t i = 0; i < n; i++) {
        bool gap = c1.sb_gap;
        c1.sb_gap = false;
        if (!c1.sbus.feed(in[i], gap)) continue;
        if (!c1.sb_auto.onFrame(c1.now_ms)) continue;  // speed not confirmed yet
        const SbusFrame& f = c1.sbus.frame();
        if (f.flags & sbus::FLAG_FRAME_LOST) c1.work.sbus_frame_lost_flags++;
        if (f.flags & sbus::FLAG_FAILSAFE) c1.work.sbus_failsafe_flags++;
        c1.work.sbus_flags = f.flags;
        c1.last_sbus_frame_ms = c1.now_ms;
        c1.sbus_any = true;
        c1.ht.onSbusFrame(f, c1.now_us);
        htRefresh();
    }
}

// RX FIFO overflow: bytes were lost and the FIFO is reset, as ESP-IDF's own
// UART driver does ("When fifo overflows, we reset the fifo"). Without the
// reset the FIFO byte count was seen to stay out of step after an overflow:
// each frame's tail only appeared with the next frame, the framer abandoned
// every frame at the false idle gap, and the FC got frames with a pause inside
// (ArduPilot: "No RC Receiver"), until a restart. Up to one FIFO (~3 ms at
// 420k) of data is dropped; a frame cut short stays invalid (CRC).
static HTB_IRAM void checkUartErrors() {
    uint32_t r;
    r = uart_ll_get_intraw_mask(U_RX) & kUartErrMask;
    if (r) {
        if (r & UART_INTR_RXFIFO_OVF) {
            uart_ll_rxfifo_rst(U_RX);
            if (c1.pt)
                c1.work.pt_rx_overruns++;
            else
                c1.work.rx2fc.uart_overrun++;
        }
        if (r & UART_INTR_FRAM_ERR) c1.work.rx2fc.uart_frame_err++;
        if (r & UART_INTR_PARITY_ERR) c1.work.rx2fc.uart_parity_err++;
        uart_ll_clr_intsts_mask(U_RX, r);
    }
    r = uart_ll_get_intraw_mask(U_FC) & kUartErrMask;
    if (r) {
        if (r & UART_INTR_RXFIFO_OVF) {
            uart_ll_rxfifo_rst(U_FC);
            c1.work.fc2rx.uart_overrun++;
        }
        if (r & UART_INTR_FRAM_ERR) c1.work.fc2rx.uart_frame_err++;
        if (r & UART_INTR_PARITY_ERR) c1.work.fc2rx.uart_parity_err++;
        uart_ll_clr_intsts_mask(U_FC, r);
    }
    r = uart_ll_get_intraw_mask(U_SB) & kUartErrMask;
    if (r) {
        if (r & UART_INTR_RXFIFO_OVF) {
            uart_ll_rxfifo_rst(U_SB);
            c1.sbus.reset();
            c1.sb_gap = true;
            c1.work.sbus_uart_overrun++;
        }
        if (r & UART_INTR_FRAM_ERR) c1.work.sbus_uart_frame_err++;
        if (r & UART_INTR_PARITY_ERR) c1.work.sbus_uart_parity_err++;
        if (r & (UART_INTR_FRAM_ERR | UART_INTR_PARITY_ERR)) c1.sb_activity += 8;  // wrong speed looks like this
        uart_ll_clr_intsts_mask(U_SB, r);
    }
}

static HTB_IRAM void resetStats() {
    LiveSnapshot& w = c1.work;
    volatile uint32_t* p;
    p = (volatile uint32_t*)&w.rx2fc;
    for (size_t i = 0; i < sizeof(DirStats) / 4; i++) p[i] = 0;
    p = (volatile uint32_t*)&w.fc2rx;
    for (size_t i = 0; i < sizeof(DirStats) / 4; i++) p[i] = 0;
    p = (volatile uint32_t*)&w.latency;
    for (size_t i = 0; i < sizeof(LatencyStats) / 4; i++) p[i] = 0;
    for (int i = 0; i <= kLatBuckets; i++) g_hist.bucket[i] = 0;
    c1.lat_sum = 0;
    c1.worst_sum = 0;
    w.sbus_frame_lost_flags = w.sbus_failsafe_flags = 0;
    w.sbus_uart_frame_err = w.sbus_uart_parity_err = w.sbus_uart_overrun = 0;
    w.pt_bytes_to_rx = w.pt_bytes_from_rx = 0;
    w.pt_rx_drops = w.pt_rx_overruns = 0;
    w.rc_gap_max_us = w.rc_gaps_over_50ms = w.rc_gaps_over_100ms = 0;
    c1.have_rc_out = false;  // the next gap starts from the next frame
}

static HTB_IRAM void handleCommands() {
    uint32_t v = g_req_recenter.load(std::memory_order_acquire);
    if (v != c1.seen_recenter) {
        c1.seen_recenter = v;
        c1.ht.requestRecenter();
    }
    v = g_req_clear.load(std::memory_order_acquire);
    if (v != c1.seen_clear) {
        c1.seen_clear = v;
        c1.ht.clearRecenter();
    }
    v = g_req_reset.load(std::memory_order_acquire);
    if (v != c1.seen_reset) {
        c1.seen_reset = v;
        resetStats();
    }
    v = g_req_selftest.load(std::memory_order_acquire);
    if (v != c1.seen_selftest) {
        c1.seen_selftest = v;
        if (g_selftest_stall.load(std::memory_order_relaxed)) {
            // Freeze without heartbeat: the supervisor must catch it (> 50 ms).
            const uint32_t t0 = cc();
            while ((cc() - t0) < c1.cpu_mhz * 300000u) {
            }
        } else {
            enterFault(Reason::SelfTest);
        }
    }
}

static HTB_IRAM void publish() {
    LiveSnapshot& w = c1.work;
    w.publish_count++;
    w.uptime_ms = c1.now_ms;
    crsf::unpackChannels(c1.eng.lastRcIn(), w.rc_in);
    crsf::unpackChannels(c1.eng.lastRcOut(), w.rc_out);
    const uint16_t* s = c1.ht.sbusRaw();
    for (int i = 0; i < 16; i++) w.sbus[i] = s[i];
    w.rc_frames_valid = w.rx2fc.type_counts[trackedTypeIndex(crsf::TYPE_RC_CHANNELS_PACKED)];
    w.rc_last_age_ms = c1.arm.everLinked() ? c1.now_ms - c1.arm.lastRcMs() : 0xFFFFFFFFu;
    w.sbus_frames = c1.sbus.frames;
    w.sbus_resyncs = c1.sbus.resyncs + c1.sbus.gap_discards;
    w.sbus_last_age_ms = c1.sbus_any ? c1.now_ms - c1.last_sbus_frame_ms : 0xFFFFFFFFu;
    w.link_up = c1.arm.linkUp();
    w.armed = c1.arm.armed();
    w.armed_switch = c1.arm.armedSwitch();
    w.fm_armed_hint = c1.arm.fmFresh() && c1.arm.fmArmedHint();
    w.fm_learned = c1.arm.fmLearned() ? 1 : 0;
    w.fm_age_ms = c1.arm.fmFresh() ? c1.now_ms - c1.arm.lastFmMs() : 0xFFFFFFFFu;
    w.sw_recenter_active = c1.ht.recenterSwitchActive();
    w.sw_disable_active = c1.ht.disableActive();
    w.passthrough = c1.pt;
    for (int i = 0; i < kNumAxes; i++) c1.ht.axisLive(i, w.axis[i]);
    w.latency.sum_lo = (uint32_t)c1.lat_sum;
    w.latency.sum_hi = (uint32_t)(c1.lat_sum >> 32);
    w.latency.worst_sum_lo = (uint32_t)c1.worst_sum;
    w.latency.worst_sum_hi = (uint32_t)(c1.worst_sum >> 32);
    w.baud_proposals = c1.bn.proposals;
    w.baud_proposed = c1.bn.proposed_baud;
    w.baud_fc_responses = c1.bn.responses;
    w.baud_fc_accepted = c1.bn.last_accepted;
    w.pt_baud = g_pt_baud.load(std::memory_order_relaxed);
    w.safe_mode = c1.safe_mode ? 1 : 0;
    w.ht_frozen = c1.ht.pitchFrozen() ? 1 : 0;
    w.sbus_fast = c1.sb_auto.fast() ? 1 : 0;
    w.sbus_locked = c1.sb_auto.locked() ? 1 : 0;
    w.sbus_baud_switches = c1.sb_auto.switches();
    g_snap.write(w);
}

// ---------------------------------------------------------------------------
// Passthrough: USB CDC <-> UART1 byte pipe. The FC side goes silent.
static HTB_IRAM void enterPassthroughNow() {
    silenceFcPin();  // FC sees no frames -> RX failsafe, until the restart that ends passthrough
    c1.pt = true;
    c1.work.pt_last_to_rx_ms = c1.now_ms;
    uint8_t dummy[RcPatchEngine::kMaxOut];
    c1.eng.abort(dummy);  // discard (FC side is going silent anyway)
    c1.tlm.reset();
    c1.q_fc.h = c1.q_fc.t = 0;
    c1.q_rx.h = c1.q_rx.t = 0;
    uint32_t baud = g_pt_req_baud.load(std::memory_order_acquire);
    uart_set_baudrate((uart_port_t)UART_NUM_RX_SIDE, baud);
    g_pt_baud.store(baud, std::memory_order_relaxed);
    c1.seen_pt_baud = g_pt_baud_gen.load(std::memory_order_acquire);
    uart_ll_rxfifo_rst(U_RX);
    g_pt_active.store(1, std::memory_order_release);
}

static HTB_IRAM void passthroughStep() {
    // Baud follows the host's CDC line coding.
    uint32_t bg = g_pt_baud_gen.load(std::memory_order_acquire);
    if (bg != c1.seen_pt_baud) {
        c1.seen_pt_baud = bg;
        // Let bytes queued at the old baud leave the wire first (bounded wait).
        uint32_t t0 = cc();
        while ((uart_ll_get_txfifo_len(U_RX) < UART_LL_FIFO_DEF_LEN || !uart_ll_is_tx_idle(U_RX)) &&
               (cc() - t0) < c1.cpu_mhz * 5000u) {
        }
        uint32_t baud = g_pt_req_baud.load(std::memory_order_acquire);
        uart_set_baudrate((uart_port_t)UART_NUM_RX_SIDE, baud);
        g_pt_baud.store(baud, std::memory_order_relaxed);
    }

    // RX -> USB
    uint32_t n = uart_ll_get_rxfifo_len(U_RX);
    if (n) {
        uint8_t in[64];
        if (n > sizeof(in)) n = sizeof(in);
        uart_ll_read_rxfifo(U_RX, in, n);
        size_t k = g_pt_from_rx.pushSome(in, n);
        c1.work.pt_bytes_from_rx += k;
        c1.work.pt_rx_drops += n - k;  // host not reading (e.g. port closed between ELRS tool steps)
    }
    // USB -> RX
    uint32_t room = uart_ll_get_txfifo_len(U_RX);
    if (room) {
        uint8_t out[64];
        if (room > sizeof(out)) room = sizeof(out);
        size_t k = g_pt_to_rx.popSome(out, room);
        if (k) {
            uart_ll_write_txfifo(U_RX, out, k);
            c1.work.pt_bytes_to_rx += k;
            c1.work.pt_last_to_rx_ms = c1.now_ms;
        }
    }
    // FC side: discard anything the FC sends; we transmit nothing to it.
    n = uart_ll_get_rxfifo_len(U_FC);
    if (n) {
        uint8_t junk[32];
        if (n > sizeof(junk)) n = sizeof(junk);
        uart_ll_read_rxfifo(U_FC, junk, n);
    }
}

// ---------------------------------------------------------------------------
static void HTB_IRAM bridgeTask(void*) {
    c1.work.boot_to_bridge_us = (uint32_t)esp_timer_get_time();
    c1.last_cc = cc();
    c1.eng.setPatchSource(&c1.patch);
    crsf::patchClear(c1.patch);
    while (c1.cfg == nullptr) adoptConfigIfIdle();
    rwdtService();  // boot (long) timeout -> running timeout, unless a flash write is open
    g_started.store(1, std::memory_order_release);

    uint32_t iter = 0;
    for (;;) {
        g_heartbeat.store(++iter, std::memory_order_relaxed);
        tick();

        if (c1.faulted) {
            // FC pin is silenced. Swallow all input, transmit nothing, stay
            // alive (heartbeat + snapshot) until the supervisor restarts us.
            uint8_t junk[64];
            uint32_t n;
            if ((n = uart_ll_get_rxfifo_len(U_RX)) != 0) uart_ll_read_rxfifo(U_RX, junk, n > 64 ? 64 : n);
            if ((n = uart_ll_get_rxfifo_len(U_FC)) != 0) uart_ll_read_rxfifo(U_FC, junk, n > 64 ? 64 : n);
            if ((n = uart_ll_get_rxfifo_len(U_SB)) != 0) uart_ll_read_rxfifo(U_SB, junk, n > 64 ? 64 : n);
            if ((c1.now_us - c1.last_pub_us) >= 10000) {
                c1.last_pub_us = c1.now_us;
                publish();
            }
            continue;
        }

        adoptConfigIfIdle();

        if (!c1.pt && g_pt_req.load(std::memory_order_acquire) != c1.seen_pt) {
            c1.seen_pt = g_pt_req.load(std::memory_order_acquire);
            enterPassthroughNow();
        }

        if (c1.pt) {
            passthroughStep();
        } else {
            rxToFc();
            qDrain(U_FC, c1.q_fc);
            checkFcTxProgress();
            fcToRx();
            qDrain(U_RX, c1.q_rx);
        }
        sbusIn();

        if ((++c1.err_div & 63) == 0) checkUartErrors();

        if ((c1.now_us - c1.last_ht_us) >= 1000) {
            c1.last_ht_us = c1.now_us;
            rwdtService();
            if (!c1.pt && c1.sb_auto.tick(c1.now_ms, c1.sb_activity)) applySbusBaud(c1.sb_auto.fast());
            handleCommands();
            htRefresh();
        }
        if ((c1.now_us - c1.last_pub_us) >= 10000) {
            c1.last_pub_us = c1.now_us;
            c1.work.loop_iterations = iter;
            publish();
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
void armBootWatchdog() {
    c1.slow_hz = rtc_clk_slow_freq_get_hz();
    if (c1.slow_hz == 0) c1.slow_hz = 136000;
    g_rwdt.inst = WDT_RWDT;
    g_rwdt.rwdt_dev = RWDT_DEV_GET();
    wdt_hal_write_protect_disable(&g_rwdt);
    wdt_hal_init(&g_rwdt, WDT_RWDT, 0, false);
    wdt_hal_set_flashboot_en(&g_rwdt, false);
    wdt_hal_write_protect_enable(&g_rwdt);
    rwdtSetTimeout(kRwdtLongMs);
    wdt_hal_write_protect_disable(&g_rwdt);
    wdt_hal_enable(&g_rwdt);
    wdt_hal_write_protect_enable(&g_rwdt);
    c1.rwdt_long = true;
    g_wdt_long_applied.store(1, std::memory_order_release);
    c1.rwdt_on = true;
}

void watchdogLong(bool on) {
    if (!on) {
        uint32_t v = g_wdt_long_req.load();
        while (v && !g_wdt_long_req.compare_exchange_weak(v, v - 1)) {
        }
        return;
    }
    g_wdt_long_req.fetch_add(1);
    // Core 1 applies it within ~1 ms. If core 1 is not running, the watchdog
    // resets the chip anyway; do not wait long.
    uint32_t t0 = millis();
    while (g_started.load() && !g_wdt_long_applied.load(std::memory_order_acquire) && millis() - t0 < 20)
        vTaskDelay(1);
}

void requestWatchdogSelfTest() { g_wdt_selftest.store(1, std::memory_order_release); }

void start(const Config& initial, bool safe_mode) {
    c1.cpu_mhz = getCpuFrequencyMhz();
    c1.safe_mode = safe_mode;
    // A controlled restart leaves the FC pad held high (see silenceFcOutput /
    // the supervisor's shutdown handler). Drive it high as a GPIO first, then
    // release the hold, then hand it to the UART (idle high): no glitch.
    silenceFcPin();
    gpio_hold_dis((gpio_num_t)PIN_FC_CRSF_OUT);
    g_cfg_buf[0] = initial;
    g_pub_idx.store(0, std::memory_order_relaxed);
    g_pub_gen.store(1, std::memory_order_release);
    g_hist.clear();

    uartSetup((uart_port_t)UART_NUM_RX_SIDE, PIN_RX_CRSF_OUT, PIN_RX_CRSF_IN, initial.crsf_baud,
              UART_PARITY_DISABLE, UART_STOP_BITS_1, false);
    uartSetup((uart_port_t)UART_NUM_FC_SIDE, PIN_FC_CRSF_OUT, PIN_FC_CRSF_IN, initial.crsf_baud,
              UART_PARITY_DISABLE, UART_STOP_BITS_1, false);
    // SBUS: 8E2, inverted, RX only.
    uartSetup((uart_port_t)UART_NUM_SBUS, UART_PIN_NO_CHANGE, PIN_SBUS_IN, sbusBaud(initial.sbus_fast),
              UART_PARITY_EVEN, UART_STOP_BITS_2, true);
    c1.applied_baud = initial.crsf_baud;
    c1.applied_sbus_fast = initial.sbus_fast ? 1 : 0;
    c1.sb_auto.start(initial.sbus_fast, 0);
    c1.sbus_gap_us = initial.sbus_fast ? 300 : 500;

    xTaskCreatePinnedToCore(bridgeTask, "bridge", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
}

bool publishConfig(const Config& c, uint32_t timeout_ms) {
    uint32_t t0 = millis();
    // Wait until core 1 has adopted the previous publish, so the buffer we are
    // about to overwrite is no longer in use.
    while (g_ack_gen.load(std::memory_order_acquire) != g_pub_gen.load(std::memory_order_acquire)) {
        if (millis() - t0 > timeout_ms) return false;
        vTaskDelay(1);
    }
    uint32_t idx = 1u - g_pub_idx.load(std::memory_order_relaxed);
    g_cfg_buf[idx] = c;
    std::atomic_thread_fence(std::memory_order_release);
    g_pub_idx.store(idx, std::memory_order_relaxed);
    g_pub_gen.store(g_pub_gen.load(std::memory_order_relaxed) + 1, std::memory_order_release);
    return true;
}

bool readSnapshot(LiveSnapshot& out) { return g_snap.read(out); }
const LatencyHist& latencyHist() { return g_hist; }

void requestRecenter() { g_req_recenter.store(g_req_recenter.load() + 1, std::memory_order_release); }
void requestRecenterClear() { g_req_clear.store(g_req_clear.load() + 1, std::memory_order_release); }
void requestStatsReset() { g_req_reset.store(g_req_reset.load() + 1, std::memory_order_release); }
void requestSelfTest(bool stall) {
    g_selftest_stall.store(stall ? 1 : 0, std::memory_order_relaxed);
    g_req_selftest.store(g_req_selftest.load() + 1, std::memory_order_release);
}

bool enterPassthrough(uint32_t baud, uint32_t timeout_ms) {
    g_pt_req_baud.store(baud, std::memory_order_relaxed);
    g_pt_req.store(g_pt_req.load() + 1, std::memory_order_release);
    uint32_t t0 = millis();
    while (!g_pt_active.load(std::memory_order_acquire)) {
        if (millis() - t0 > timeout_ms) return false;
        vTaskDelay(1);
    }
    return true;
}

void setPassthroughBaud(uint32_t baud) {
    g_pt_req_baud.store(baud, std::memory_order_relaxed);
    g_pt_baud_gen.store(g_pt_baud_gen.load() + 1, std::memory_order_release);
}

bool passthroughActive() { return g_pt_active.load(std::memory_order_acquire) != 0; }
PtRing& ptToReceiver() { return g_pt_to_rx; }
PtRing& ptFromReceiver() { return g_pt_from_rx; }
uint32_t heartbeat() { return g_heartbeat.load(std::memory_order_relaxed); }
bool started() { return g_started.load(std::memory_order_acquire) != 0; }
uint32_t faultCode() { return g_fault.load(std::memory_order_acquire); }
void silenceFcOutput() { silenceFcPin(); }

ArmView armView() {
    LiveSnapshot s;
    ArmView v{false, false};
    if (g_snap.read(s)) {
        v.link_up = s.link_up;
        v.armed = s.armed;
    }
    return v;
}

}  // namespace bridge
}  // namespace htb
