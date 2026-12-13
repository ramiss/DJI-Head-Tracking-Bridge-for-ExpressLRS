#include "diag/status_json.h"

#include "bridge/bridge_core.h"
#include "driver/temperature_sensor.h"
#include "config/config_manager.h"
#include "diag/latency_hist.h"
#include "diag/supervisor.h"
#include "net/wifi_mgr.h"
#include "proto/crsf.h"
#include "usb/usb_mgr.h"
#include "version.h"

namespace htb {
namespace status {

namespace {

struct Rates {
    float rc_fps = 0, sbus_fps = 0, rx_bps = 0, fc_bps = 0, tlm_fps = 0, loops = 0;
};

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
Rates s_rates;
LiveSnapshot s_prev;
uint32_t s_prev_ms = 0;
bool s_have_prev = false;

temperature_sensor_handle_t s_tsens = nullptr;
bool s_tsens_failed = false;
volatile float s_temp_c = NAN;

Rates rates() {
    portENTER_CRITICAL(&s_mux);
    Rates r = s_rates;
    portEXIT_CRITICAL(&s_mux);
    return r;
}

const char* axisStateName(uint8_t s) {
    switch (s) {
        case AXIS_STATE_LIVE: return "live";
        case AXIS_STATE_PARKED: return "locked";  // lock center switch
        case AXIS_STATE_SBUS_LOST: return "sbus-lost";
        case AXIS_STATE_DISABLED: return "disabled";
        default: return "no-target";
    }
}

int us(uint16_t raw) { return (int)(crsf::rawToUs(raw) + 0.5f); }

void dirJson(JsonObject o, const DirStats& d, float bps) {
    o["bytes"] = d.bytes;
    o["frames"] = d.frames_ok;
    o["crc"] = d.crc_errors;
    o["ovr"] = d.uart_overrun;
    o["fe"] = d.uart_frame_err;
    o["pe"] = d.uart_parity_err;
    o["drops"] = d.tx_drops;
    o["bps"] = (int)bps;
    JsonObject t = o["types"].to<JsonObject>();
    for (int i = 0; i < kNumTrackedTypes; i++)
        if (d.type_counts[i]) t[frameTypeName(kTrackedTypes[i])] = d.type_counts[i];
    if (d.other_types) t["OTHER"] = d.other_types;
}

float cyclesToUs(uint64_t c) { return (float)c / (float)getCpuFrequencyMhz(); }

}  // namespace

void tickTemperature() {
    if (!s_tsens && !s_tsens_failed) {
        // 20..100 C range: the chip runs warm (Arduino's temperatureRead() uses 10..50 C).
        temperature_sensor_config_t c = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
        if (temperature_sensor_install(&c, &s_tsens) != ESP_OK || temperature_sensor_enable(s_tsens) != ESP_OK) {
            s_tsens_failed = true;
            s_tsens = nullptr;
            return;
        }
    }
    float t;
    if (s_tsens && temperature_sensor_get_celsius(s_tsens, &t) == ESP_OK) s_temp_c = t;
}

// USB log of large SBUS steps per axis (flip diagnostics, see ht/edge_hold.h).
static void logBigSteps(const LiveSnapshot& s) {
    static uint16_t logged[kNumAxes] = {0};
    static bool init = false;
    for (int i = 0; i < kNumAxes; i++) {
        const AxisLive& a = s.axis[i];
        if (!init) {
            logged[i] = a.big_steps;
            continue;
        }
        if (a.big_steps == logged[i] || a.trace_n < 8) continue;  // wait for the frames after it
        logged[i] = a.big_steps;
        usb::log("ht: %s step (flips %u, steps %u, hold %d): %u %u %u [%u] %u %u %u %u", kAxisNames[i], a.flips,
                 a.big_steps, a.hold, a.trace[0], a.trace[1], a.trace[2], a.trace[3], a.trace[4], a.trace[5],
                 a.trace[6], a.trace[7]);
    }
    init = true;
}

void tickRates() {
    LiveSnapshot s;
    if (!bridge::readSnapshot(s)) return;
    logBigSteps(s);
    uint32_t now = millis();
    if (s_have_prev && now != s_prev_ms) {
        float dt = (now - s_prev_ms) / 1000.0f;
        Rates r;
        int rc = trackedTypeIndex(crsf::TYPE_RC_CHANNELS_PACKED);
        r.rc_fps = (s.rx2fc.type_counts[rc] - s_prev.rx2fc.type_counts[rc]) / dt;
        r.sbus_fps = (s.sbus_frames - s_prev.sbus_frames) / dt;
        r.rx_bps = (s.rx2fc.bytes - s_prev.rx2fc.bytes) / dt;
        r.fc_bps = (s.fc2rx.bytes - s_prev.fc2rx.bytes) / dt;
        r.tlm_fps = (s.fc2rx.frames_ok - s_prev.fc2rx.frames_ok) / dt;
        r.loops = (s.loop_iterations - s_prev.loop_iterations) / dt;
        portENTER_CRITICAL(&s_mux);
        s_rates = r;
        portEXIT_CRITICAL(&s_mux);
    }
    s_prev = s;
    s_prev_ms = now;
    s_have_prev = true;
}

size_t buildJson(char* buf, size_t cap) {
    LiveSnapshot s;
    if (!bridge::readSnapshot(s)) return 0;
    Rates r = rates();
    Config cfg = cfgmgr::current();
    JsonDocument d;

    d["t"] = s.uptime_ms;
    JsonArray a;
    a = d["rc_in"].to<JsonArray>();
    for (int i = 0; i < 16; i++) a.add(us(s.rc_in[i]));
    a = d["rc_out"].to<JsonArray>();
    for (int i = 0; i < 16; i++) a.add(us(s.rc_out[i]));
    a = d["sbus"].to<JsonArray>();
    for (int i = 0; i < 16; i++) a.add(us(s.sbus[i]));
    a = d["targets"].to<JsonArray>();
    for (int i = 0; i < kNumAxes; i++) a.add(cfg.ht_enabled ? cfg.axis[i].target_crsf_ch : 0);
    a = d["sources"].to<JsonArray>();
    for (int i = 0; i < kNumAxes; i++) a.add(cfg.axis[i].source_sbus_ch);

    JsonObject link = d["link"].to<JsonObject>();
    link["up"] = (bool)s.link_up;
    link["fps"] = (int)(r.rc_fps + 0.5f);
    link["age_ms"] = s.rc_last_age_ms == 0xFFFFFFFFu ? -1 : (long)s.rc_last_age_ms;
    link["gap_max_ms"] = roundf(s.rc_gap_max_us / 100.0f) / 10.0f;
    link["gaps50"] = s.rc_gaps_over_50ms;
    link["gaps100"] = s.rc_gaps_over_100ms;

    JsonObject sb = d["sbus_st"].to<JsonObject>();
    sb["fps"] = (int)(r.sbus_fps + 0.5f);
    sb["frames"] = s.sbus_frames;
    sb["flags"] = s.sbus_flags;
    sb["lost_flags"] = s.sbus_frame_lost_flags;
    sb["failsafe_flags"] = s.sbus_failsafe_flags;
    sb["age_ms"] = s.sbus_last_age_ms == 0xFFFFFFFFu ? -1 : (long)s.sbus_last_age_ms;
    sb["resyncs"] = s.sbus_resyncs;
    sb["fe"] = s.sbus_uart_frame_err;
    sb["pe"] = s.sbus_uart_parity_err;
    sb["ovr"] = s.sbus_uart_overrun;
    sb["baud"] = s.sbus_fast ? 200000 : 100000;  // actual (auto-detected) speed
    sb["locked"] = (bool)s.sbus_locked;
    sb["baud_switches"] = s.sbus_baud_switches;

    d["armed"] = (bool)s.armed;
    d["armed_sw"] = (bool)s.armed_switch;
    d["armed_latched"] = supervisor::armedLatched();
    d["fm"] = (const char*)s.flight_mode;  // copy, not a pointer (see config_model toJson)
    d["fm_armed"] = (bool)s.fm_armed_hint;
    d["fm_fresh"] = s.fm_age_ms != 0xFFFFFFFFu;
    d["fm_learned"] = (bool)s.fm_learned;

    d["ht_frozen"] = (bool)s.ht_frozen;
    JsonArray ax = d["axes"].to<JsonArray>();
    for (int i = 0; i < kNumAxes; i++) {
        JsonObject o = ax.add<JsonObject>();
        o["state"] = axisStateName(s.axis[i].state);
        o["out"] = s.axis[i].out_us;
        o["live"] = s.axis[i].live_us;
        o["in"] = s.axis[i].in_us;
        o["blend"] = s.axis[i].blend_pct;
        o["rc"] = roundf(s.axis[i].n_rc * 1000.0f) / 1000.0f;
        o["hold"] = s.axis[i].hold;
        o["flips"] = s.axis[i].flips;
        o["steps"] = s.axis[i].big_steps;
        o["max_step"] = s.axis[i].max_step_us;
        JsonArray tr = o["trace"].to<JsonArray>();
        for (int k = 0; k < s.axis[i].trace_n && k < 8; k++) tr.add(s.axis[i].trace[k]);
    }
    JsonObject sw = d["sw"].to<JsonObject>();
    sw["recenter"] = (bool)s.sw_recenter_active;
    sw["disable"] = (bool)s.sw_disable_active;

    JsonObject pt = d["pt"].to<JsonObject>();
    pt["active"] = (bool)s.passthrough;
    pt["baud"] = s.pt_baud;
    pt["to_rx"] = s.pt_bytes_to_rx;
    pt["from_rx"] = s.pt_bytes_from_rx;
    pt["rx_drops"] = s.pt_rx_drops;
    pt["rx_ovr"] = s.pt_rx_overruns;
    pt["idle_s"] = s.passthrough ? (s.uptime_ms - s.pt_last_to_rx_ms) / 1000u : 0;
    pt["idle_limit_s"] = kPtIdleTimeoutMs / 1000u;

    JsonObject dirs = d["dirs"].to<JsonObject>();
    dirJson(dirs["rx2fc"].to<JsonObject>(), s.rx2fc, r.rx_bps);
    dirJson(dirs["fc2rx"].to<JsonObject>(), s.fc2rx, r.fc_bps);

    JsonObject lat = d["lat"].to<JsonObject>();
    const LatencyStats& L = s.latency;
    lat["mode"] = s.bridge_mode ? "store_forward" : "cut_through";
    lat["n"] = L.count;
    if (L.count) {
        uint64_t sum = ((uint64_t)L.sum_hi << 32) | L.sum_lo;
        uint64_t wsum = ((uint64_t)L.worst_sum_hi << 32) | L.worst_sum_lo;
        lat["min"] = roundf(cyclesToUs(L.min_cyc) * 100) / 100;
        lat["avg"] = roundf(cyclesToUs(sum / L.count) * 100) / 100;
        lat["max"] = roundf(cyclesToUs(L.max_cyc) * 100) / 100;
        lat["p99"] = roundf(latencyPercentileUs(bridge::latencyHist().bucket, kLatBuckets + 1, 0.99f,
                                                (float)getCpuFrequencyMhz()) * 100) / 100;
        lat["worst_avg"] = roundf(cyclesToUs(wsum / L.count) * 10) / 10;
        lat["worst_max"] = roundf(cyclesToUs(L.worst_max_cyc) * 10) / 10;
    }

    JsonObject bn = d["baud_neg"].to<JsonObject>();
    bn["proposals"] = s.baud_proposals;
    bn["proposed"] = s.baud_proposed;
    bn["responses"] = s.baud_fc_responses;
    bn["accepted"] = (bool)s.baud_fc_accepted;

    JsonObject w = d["wifi"].to<JsonObject>();
    w["on"] = wifi::isOn();
    w["forced_s"] = wifi::forcedRemainingMs() / 1000;
    w["idle_off_in_s"] = (wifi::idleOffRemainingMs() + 999) / 1000;
    w["clients"] = wifi::clientCount();
    w["stay_armed"] = cfgmgr::current().wifi.stay_on_armed;
    w["ssid"] = wifi::ssid();

    JsonObject sys = d["sys"].to<JsonObject>();
    sys["fw"] = HTB_FW_VERSION;
    sys["boot_to_bridge_us"] = s.boot_to_bridge_us;
    {
        const float t = s_temp_c;
        if (t == t) sys["temp_c"] = roundf(t * 10.0f) / 10.0f;  // chip internal sensor (not NaN)
    }
    sys["heap"] = ESP.getFreeHeap();
    sys["heap_min"] = ESP.getMinFreeHeap();   // lowest since boot
    sys["heap_blk"] = ESP.getMaxAllocHeap();  // largest contiguous block
    sys["dirty"] = cfgmgr::dirty();
    sys["loops_per_s"] = (long)r.loops;
    sys["max_stall_ms"] = supervisor::maxObservedStallMs();
    sys["ht"] = (bool)s.ht_enabled;
    BootInfo bi = supervisor::bootInfo();
    sys["safe_mode"] = (bool)s.safe_mode;
    sys["last_reset"] = reasonName(bi.last);
    sys["last_reset_fault"] = isFault(bi.last);
    sys["fault_restarts"] = bi.consecutive;
    sys["wifi_locked"] = bi.wifi_locked;
    sys["fault"] = s.fault_code ? reasonName((Reason)s.fault_code) : "";
    store::LoadResult lr = cfgmgr::loadResult();
    sys["cfg_load"] = lr == store::LoadResult::Loaded     ? "nvs"
                      : lr == store::LoadResult::Defaults ? "defaults"
                      : lr == store::LoadResult::RtcCopy  ? "rtc copy (safe mode)"
                                                          : "corrupt-defaults";

    if (measureJson(d) + 1 > cap) return 0;
    return serializeJson(d, buf, cap);
}

void buildText(String& o) {
    LiveSnapshot s;
    if (!bridge::readSnapshot(s)) {
        o = "status unavailable\r\n";
        return;
    }
    Rates r = rates();
    char b[160];
    o = "";
    snprintf(b, sizeof(b), "HT-Bridge %s  uptime %lu ms  boot->bridge %lu us\r\n", HTB_FW_VERSION,
             (unsigned long)s.uptime_ms, (unsigned long)s.boot_to_bridge_us);
    o += b;
    snprintf(b, sizeof(b), "ELRS link: %s  %.0f fps   SBUS: %.0f fps flags=0x%02X   armed: %s (switch %s, FM '%s')\r\n",
             s.link_up ? "UP" : "down", r.rc_fps, r.sbus_fps, s.sbus_flags, s.armed ? "YES" : "no",
             s.armed_switch ? "on" : "off", s.flight_mode);
    o += b;
    static const char* names[] = {"pitch", "yaw", "roll"};
    for (int i = 0; i < kNumAxes; i++) {
        snprintf(b, sizeof(b), "  %-5s %-9s out %4u us (live %4u, blend %u%%)\r\n", names[i],
                 axisStateName(s.axis[i].state), s.axis[i].out_us, s.axis[i].live_us, s.axis[i].blend_pct);
        o += b;
    }
    snprintf(b, sizeof(b), "RX->FC: %lu B, %lu frames, %lu crc err, %lu ovr | FC->RX: %lu B, %lu frames, %lu crc err\r\n",
             (unsigned long)s.rx2fc.bytes, (unsigned long)s.rx2fc.frames_ok, (unsigned long)s.rx2fc.crc_errors,
             (unsigned long)s.rx2fc.uart_overrun, (unsigned long)s.fc2rx.bytes, (unsigned long)s.fc2rx.frames_ok,
             (unsigned long)s.fc2rx.crc_errors);
    o += b;
    snprintf(b, sizeof(b), "RC to FC: longest gap %.1f ms, gaps >50 ms: %lu, >100 ms: %lu\r\n", s.rc_gap_max_us / 1000.0f,
             (unsigned long)s.rc_gaps_over_50ms, (unsigned long)s.rc_gaps_over_100ms);
    o += b;
    if (s.latency.count) {
        uint64_t sum = ((uint64_t)s.latency.sum_hi << 32) | s.latency.sum_lo;
        snprintf(b, sizeof(b), "Added latency (%s): min %.2f avg %.2f max %.2f us over %lu RC frames\r\n",
                 s.bridge_mode ? "store-forward" : "cut-through", cyclesToUs(s.latency.min_cyc),
                 cyclesToUs(sum / s.latency.count), cyclesToUs(s.latency.max_cyc), (unsigned long)s.latency.count);
        o += b;
    }
    snprintf(b, sizeof(b), "Wi-Fi: %s  passthrough: %s  config: %s\r\n", wifi::isOn() ? "on" : "off",
             s.passthrough ? "ACTIVE" : "off", cfgmgr::dirty() ? "unsaved changes" : "saved");
    o += b;
    {
        BootInfo bi = supervisor::bootInfo();
        snprintf(b, sizeof(b), "Last reset: %s  (consecutive fault restarts: %u)%s\r\n", reasonName(bi.last),
                 bi.consecutive, s.safe_mode ? "  SAFE MODE: head tracking forced off" : "");
        o += b;
    }
    if (s.passthrough) {
        snprintf(b, sizeof(b), "Passthrough: baud %lu, to RX %lu B, from RX %lu B, dropped %lu B, overruns %lu, idle %lu s\r\n",
                 (unsigned long)s.pt_baud, (unsigned long)s.pt_bytes_to_rx, (unsigned long)s.pt_bytes_from_rx,
                 (unsigned long)s.pt_rx_drops, (unsigned long)s.pt_rx_overruns,
                 (unsigned long)((s.uptime_ms - s.pt_last_to_rx_ms) / 1000u));
        o += b;
    }
    if (s.baud_proposals)
        o += "WARNING: CRSF baud negotiation seen; disable it on the FC (crsf_use_negotiated_baud = OFF)\r\n";
}

}  // namespace status
}  // namespace htb
