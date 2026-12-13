#include "config/config_model.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "htb_attr.h"

namespace htb {

const char* const kAxisNames[kNumAxes] = {"pitch", "yaw", "roll"};

const uint32_t kCrsfBauds[] = {115200, 400000, 416666, 420000, 921600, 1870000};
const size_t kNumCrsfBauds = sizeof(kCrsfBauds) / sizeof(kCrsfBauds[0]);

// Values accepted by esp_wifi_set_max_tx_power (quarter-dBm steps rounded).
const float kTxPowersDbm[] = {2, 5, 7, 8.5f, 11, 13, 15, 17, 18.5f, 19, 19.5f};
const size_t kNumTxPowers = sizeof(kTxPowersDbm) / sizeof(kTxPowersDbm[0]);

bool isValidCrsfBaud(uint32_t baud) {
    for (size_t i = 0; i < kNumCrsfBauds; i++)
        if (kCrsfBauds[i] == baud) return true;
    return false;
}

bool isValidTxPower(float dbm) {
    for (size_t i = 0; i < kNumTxPowers; i++)
        if (fabsf(kTxPowersDbm[i] - dbm) < 0.01f) return true;
    return false;
}

static AxisCfg defaultAxis(uint8_t src) {
    AxisCfg a{};
    a.enabled = true;
    a.source_sbus_ch = src;
    a.target_crsf_ch = 0;  // none until the user chooses
    a.in_min = 988;
    a.in_center = 1500;
    a.in_max = 2012;
    a.reverse = false;
    a.edge_hold = true;  // the O4 flips yaw/roll at the range ends; harmless on pitch
    a.deadband = 0.0f;
    a.expo = 0.0f;
    a.gain = 1.4f;
    a.out_min = 988;
    a.out_center = 1500;
    a.out_max = 2012;
    a.park_offset = 0;
    return a;
}

Config defaultConfig() {
    Config c{};
    c.crsf_baud = 420000;
    c.bridge_mode = BridgeMode::CutThrough;
    c.sbus_fast = false;

    c.ht_enabled = true;
    c.allow_stick_channels = false;
    c.ramp_ms = 300;
    c.sbus_timeout_ms = 100;
    c.sbus_hold_ms = 500;
    c.pitch_freeze = true;
    c.axis[AXIS_PITCH] = defaultAxis(14);
    c.axis[AXIS_YAW] = defaultAxis(15);
    c.axis[AXIS_ROLL] = defaultAxis(16);

    c.sw_recenter = {0, 1700, 2100};
    c.sw_disable = {0, 1700, 2100};
    c.sw_arm = {5, 1525, 2100};  // CH5 above centre
    for (int i = 0; i < kNumAxes; i++) c.lock_offset[i] = 0;
    c.arm_use_fm_hint = false;

    c.wifi.ssid[0] = '\0';
    strncpy(c.wifi.password, "htbridge", sizeof(c.wifi.password));
    c.wifi.channel = 6;
    c.wifi.tx_power_dbm = 5.0f;  // ~3 mW: ample for a few metres, less heat on the bench
    c.wifi.on_delay_ms = 2000;
    c.wifi.idle_off = false;  // off by default: the BOOT button is usually not reachable in the airframe
    c.wifi.idle_off_s = 300;
    c.wifi.stay_on_armed = false;  // spec: Wi-Fi off when armed
    return c;
}

// ---------------------------------------------------------------------------
void ValidationResult::add(const char* field, const char* fmt, ...) {
    if (count >= kMax) return;
    ValidationError& e = errors[count++];
    snprintf(e.field, sizeof(e.field), "%s", field);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e.msg, sizeof(e.msg), fmt, ap);
    va_end(ap);
}

bool ValidationResult::has(const char* field) const {
    for (int i = 0; i < count; i++)
        if (strcmp(errors[i].field, field) == 0) return true;
    return false;
}

static void checkLimits(ValidationResult& r, const char* axis, const char* which, uint16_t mn,
                        uint16_t ct, uint16_t mx) {
    char f[48];
    snprintf(f, sizeof(f), "ht.axes.%s.%s_min", axis, which);
    if (mn < 800 || mx > 2200) r.add(f, "%s limits must be within 800..2200 us", which);
    if (!(mn < ct && ct < mx)) r.add(f, "%s limits must satisfy min < center < max", which);
}

static void checkSwitch(ValidationResult& r, const char* name, const SwitchCfg& s) {
    char f[48];
    snprintf(f, sizeof(f), "switches.%s.ch", name);
    if (s.ch > kNumChannels) r.add(f, "channel must be 0 (none) or 1..16");
    snprintf(f, sizeof(f), "switches.%s.min", name);
    if (s.min_us < kSwitchRangeMin || s.max_us > kSwitchRangeMax || s.min_us >= s.max_us)
        r.add(f, "range must satisfy 900 <= min < max <= 2100 us");
}

// Fills the caller's result (3.4 KB): no second copy on the caller's stack.
void validateInto(const Config& c, ValidationResult& r) {
    r.count = 0;
    char f[48];

    if (!isValidCrsfBaud(c.crsf_baud)) r.add("link.crsf_baud", "unsupported baud rate");
    if (c.bridge_mode != BridgeMode::CutThrough && c.bridge_mode != BridgeMode::StoreForward)
        r.add("link.bridge_mode", "unknown bridge mode");
    // Cut-through requires equal baud on both CRSF UARTs. The model has a single
    // crsf_baud used for both, so equality holds by construction.

    if (c.ramp_ms < 20 || c.ramp_ms > 5000) r.add("ht.ramp_ms", "ramp must be 20..5000 ms");
    if (c.sbus_timeout_ms < 20 || c.sbus_timeout_ms > 1000)
        r.add("ht.sbus_timeout_ms", "SBUS timeout must be 20..1000 ms");
    if (c.sbus_hold_ms > 5000) r.add("ht.sbus_hold_ms", "SBUS hold must be 0..5000 ms");

    checkSwitch(r, "recenter", c.sw_recenter);
    checkSwitch(r, "disable", c.sw_disable);
    checkSwitch(r, "arm", c.sw_arm);
    for (int i = 0; i < kNumAxes; i++) {
        if (c.lock_offset[i] < -500 || c.lock_offset[i] > 500) {
            snprintf(f, sizeof(f), "switches.disable.offset.%s", kAxisNames[i]);
            r.add(f, "lock offset must be -500..500 us");
        }
    }

    for (int i = 0; i < kNumAxes; i++) {
        const AxisCfg& a = c.axis[i];
        const char* n = kAxisNames[i];
        snprintf(f, sizeof(f), "ht.axes.%s.source_sbus_ch", n);
        if (a.source_sbus_ch < 1 || a.source_sbus_ch > kNumChannels)
            r.add(f, "SBUS source channel must be 1..16");
        checkLimits(r, n, "in", a.in_min, a.in_center, a.in_max);
        checkLimits(r, n, "out", a.out_min, a.out_center, a.out_max);
        snprintf(f, sizeof(f), "ht.axes.%s.deadband", n);
        if (!(a.deadband >= 0.0f && a.deadband <= 0.2f)) r.add(f, "deadband must be 0..0.2");
        snprintf(f, sizeof(f), "ht.axes.%s.expo", n);
        if (!(a.expo >= 0.0f && a.expo <= 1.0f)) r.add(f, "expo must be 0..1");
        snprintf(f, sizeof(f), "ht.axes.%s.gain", n);
        if (!(a.gain >= 0.1f && a.gain <= 3.0f)) r.add(f, "gain must be 0.1..3");
        snprintf(f, sizeof(f), "ht.axes.%s.park_offset", n);
        if (a.park_offset < -500 || a.park_offset > 500) r.add(f, "park offset must be -500..500 us");

        // --- Target channel guards (safety) ---
        snprintf(f, sizeof(f), "ht.axes.%s.target_crsf_ch", n);
        const uint8_t t = a.target_crsf_ch;
        if (t == 0) continue;
        if (t > kNumChannels) {
            r.add(f, "target channel must be 0 (none) or 1..16");
            continue;
        }
        if (t <= 4 && !c.allow_stick_channels)
            r.add(f, "CH%u is a stick channel; enable 'allow stick channels' to use it", t);
        if (t == c.sw_arm.ch) r.add(f, "CH%u is the arm channel", t);
        if (t == c.sw_recenter.ch) r.add(f, "CH%u is the recenter switch channel", t);
        if (t == c.sw_disable.ch) r.add(f, "CH%u is the lock center switch channel", t);
        for (int j = 0; j < i; j++) {
            if (c.axis[j].target_crsf_ch == t)
                r.add(f, "CH%u is already the %s target", t, kAxisNames[j]);
        }
    }

    // Wi-Fi
    size_t sl = strnlen(c.wifi.ssid, sizeof(c.wifi.ssid));
    if (sl >= sizeof(c.wifi.ssid)) r.add("wifi.ssid", "SSID too long (max 32)");
    for (size_t i = 0; i < sl; i++) {
        if ((unsigned char)c.wifi.ssid[i] < 0x20 || (unsigned char)c.wifi.ssid[i] > 0x7e) {
            r.add("wifi.ssid", "SSID must be printable ASCII");
            break;
        }
    }
    size_t pl = strnlen(c.wifi.password, sizeof(c.wifi.password));
    if (pl != 0 && (pl < 8 || pl > 63)) r.add("wifi.password", "password must be empty or 8..63 chars");
    if (c.wifi.channel < 1 || c.wifi.channel > 13) r.add("wifi.channel", "channel must be 1..13");
    if (!isValidTxPower(c.wifi.tx_power_dbm)) r.add("wifi.tx_power_dbm", "unsupported TX power");
    if (c.wifi.on_delay_ms > 60000) r.add("wifi.on_delay_ms", "delay must be 0..60000 ms");
    if (c.wifi.idle_off_s < 30 || c.wifi.idle_off_s > 3600) r.add("wifi.idle_off_s", "idle timeout must be 30..3600 s");
}

ValidationResult validate(const Config& c) {
    ValidationResult r;
    validateInto(c, r);
    return r;
}

// ---------------------------------------------------------------------------
HTB_IRAM bool runtimeGuardsOk(const Config& c) {
    if (c.bridge_mode != BridgeMode::CutThrough && c.bridge_mode != BridgeMode::StoreForward) return false;
    if (c.sw_arm.ch > kNumChannels || c.sw_recenter.ch > kNumChannels || c.sw_disable.ch > kNumChannels)
        return false;
    for (int i = 0; i < kNumAxes; i++) {
        const AxisCfg& a = c.axis[i];
        if (a.source_sbus_ch < 1 || a.source_sbus_ch > kNumChannels) return false;
        if (!(a.out_min >= 800 && a.out_max <= 2200 && a.out_min < a.out_center && a.out_center < a.out_max))
            return false;
        if (!(a.in_min < a.in_center && a.in_center < a.in_max)) return false;
        if (!(a.gain >= 0.1f && a.gain <= 3.0f)) return false;  // also rejects NaN
        if (!(a.deadband >= 0.0f && a.deadband <= 0.2f)) return false;
        if (!(a.expo >= 0.0f && a.expo <= 1.0f)) return false;
        const uint8_t t = a.target_crsf_ch;
        if (t == 0) continue;
        if (t > kNumChannels) return false;
        if (t <= 4 && !c.allow_stick_channels) return false;
        if (t == c.sw_arm.ch || t == c.sw_recenter.ch || t == c.sw_disable.ch) return false;
        for (int j = 0; j < i; j++)
            if (c.axis[j].target_crsf_ch == t) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
static const char* modeName(BridgeMode m) {
    return m == BridgeMode::StoreForward ? "store_forward" : "cut_through";
}

static void switchToJson(const SwitchCfg& s, JsonObject o) {
    o["ch"] = s.ch;
    o["min"] = s.min_us;
    o["max"] = s.max_us;
}

// Round floats to 3 decimals so JSON stays readable and round-trips stably.
static float r3(float v) { return roundf(v * 1000.0f) / 1000.0f; }

void toJson(const Config& c, JsonObject o) {
    o["schema"] = kConfigSchemaVersion;
    JsonObject link = o["link"].to<JsonObject>();
    link["crsf_baud"] = c.crsf_baud;
    link["bridge_mode"] = modeName(c.bridge_mode);
    link["sbus_fast"] = c.sbus_fast;

    JsonObject ht = o["ht"].to<JsonObject>();
    ht["enabled"] = c.ht_enabled;
    ht["allow_stick_channels"] = c.allow_stick_channels;
    ht["ramp_ms"] = c.ramp_ms;
    ht["sbus_timeout_ms"] = c.sbus_timeout_ms;
    ht["sbus_hold_ms"] = c.sbus_hold_ms;
    ht["pitch_freeze"] = c.pitch_freeze;
    JsonObject axes = ht["axes"].to<JsonObject>();
    for (int i = 0; i < kNumAxes; i++) {
        const AxisCfg& a = c.axis[i];
        JsonObject j = axes[kAxisNames[i]].to<JsonObject>();
        j["enabled"] = a.enabled;
        j["source_sbus_ch"] = a.source_sbus_ch;
        j["target_crsf_ch"] = a.target_crsf_ch;
        j["in_min"] = a.in_min;
        j["in_center"] = a.in_center;
        j["in_max"] = a.in_max;
        j["reverse"] = a.reverse;
        j["edge_hold"] = a.edge_hold;
        j["deadband"] = r3(a.deadband);
        j["expo"] = r3(a.expo);
        j["gain"] = r3(a.gain);
        j["out_min"] = a.out_min;
        j["out_center"] = a.out_center;
        j["out_max"] = a.out_max;
        j["park_offset"] = a.park_offset;
    }

    JsonObject sw = o["switches"].to<JsonObject>();
    switchToJson(c.sw_recenter, sw["recenter"].to<JsonObject>());
    {
        JsonObject d = sw["disable"].to<JsonObject>();
        switchToJson(c.sw_disable, d);
        JsonObject off = d["offset"].to<JsonObject>();
        for (int i = 0; i < kNumAxes; i++) off[kAxisNames[i]] = c.lock_offset[i];
    }
    switchToJson(c.sw_arm, sw["arm"].to<JsonObject>());
    sw["arm_use_fm_hint"] = c.arm_use_fm_hint;

    JsonObject w = o["wifi"].to<JsonObject>();
    // Cast: ArduinoJson 7 treats const char[N] as a string literal and stores only a
    // pointer. Callers often pass a temporary Config (cfgmgr::current()), so force a copy.
    w["ssid"] = (const char*)c.wifi.ssid;
    w["password"] = (const char*)c.wifi.password;
    w["channel"] = c.wifi.channel;
    w["tx_power_dbm"] = r3(c.wifi.tx_power_dbm);
    w["on_delay_ms"] = c.wifi.on_delay_ms;
    w["idle_off"] = c.wifi.idle_off;
    w["idle_off_s"] = c.wifi.idle_off_s;
    w["stay_on_armed"] = c.wifi.stay_on_armed;
}

// ---- merge helpers ---------------------------------------------------------
namespace {

struct Merger {
    ValidationResult& errs;
    char path[48];

    void setPath(const char* prefix, const char* key) {
        if (prefix[0])
            snprintf(path, sizeof(path), "%s.%s", prefix, key);
        else
            snprintf(path, sizeof(path), "%s", key);
    }

    template <typename T>
    void integer(JsonObjectConst o, const char* prefix, const char* key, T& dst, long mn, long mx) {
        JsonVariantConst v = o[key];
        if (v.isNull()) return;
        setPath(prefix, key);
        if (!v.is<long>()) {
            // Accept integral floats (e.g. 1500.0 from JS).
            if (v.is<double>()) {
                double d = v.as<double>();
                if (d == floor(d) && d >= mn && d <= mx) {
                    dst = (T)(long)d;
                    return;
                }
            }
            errs.add(path, "expected an integer");
            return;
        }
        long x = v.as<long>();
        if (x < mn || x > mx) {
            errs.add(path, "value %ld out of range", x);
            return;
        }
        dst = (T)x;
    }

    void real(JsonObjectConst o, const char* prefix, const char* key, float& dst) {
        JsonVariantConst v = o[key];
        if (v.isNull()) return;
        setPath(prefix, key);
        if (!v.is<double>() && !v.is<long>()) {
            errs.add(path, "expected a number");
            return;
        }
        dst = v.as<float>();
    }

    void boolean(JsonObjectConst o, const char* prefix, const char* key, bool& dst) {
        JsonVariantConst v = o[key];
        if (v.isNull()) return;
        setPath(prefix, key);
        if (!v.is<bool>()) {
            errs.add(path, "expected true/false");
            return;
        }
        dst = v.as<bool>();
    }

    void str(JsonObjectConst o, const char* prefix, const char* key, char* dst, size_t cap) {
        JsonVariantConst v = o[key];
        if (v.isNull()) return;
        setPath(prefix, key);
        if (!v.is<const char*>()) {
            errs.add(path, "expected a string");
            return;
        }
        const char* s = v.as<const char*>();
        if (strlen(s) >= cap) {
            errs.add(path, "string too long (max %u)", (unsigned)(cap - 1));
            return;
        }
        strncpy(dst, s, cap);
        dst[cap - 1] = '\0';
    }

    void sw(JsonObjectConst parent, const char* name, SwitchCfg& s) {
        JsonObjectConst o = parent[name];
        if (o.isNull()) return;
        char p[32];
        snprintf(p, sizeof(p), "switches.%s", name);
        integer(o, p, "ch", s.ch, 0, 255);
        integer(o, p, "min", s.min_us, 0, 65535);
        integer(o, p, "max", s.max_us, 0, 65535);
    }
};

}  // namespace

void mergeJson(JsonVariantConst in, Config& c, ValidationResult& errs) {
    Merger m{errs, {0}};
    JsonObjectConst root = in.as<JsonObjectConst>();
    if (root.isNull()) {
        errs.add("", "expected a JSON object");
        return;
    }

    JsonObjectConst link = root["link"];
    if (!link.isNull()) {
        m.integer(link, "link", "crsf_baud", c.crsf_baud, 0, 10000000);
        JsonVariantConst bm = link["bridge_mode"];
        if (!bm.isNull()) {
            const char* s = bm.as<const char*>();
            if (s && strcmp(s, "cut_through") == 0)
                c.bridge_mode = BridgeMode::CutThrough;
            else if (s && strcmp(s, "store_forward") == 0)
                c.bridge_mode = BridgeMode::StoreForward;
            else
                errs.add("link.bridge_mode", "must be 'cut_through' or 'store_forward'");
        }
        m.boolean(link, "link", "sbus_fast", c.sbus_fast);
    }

    JsonObjectConst ht = root["ht"];
    if (!ht.isNull()) {
        m.boolean(ht, "ht", "enabled", c.ht_enabled);
        m.boolean(ht, "ht", "allow_stick_channels", c.allow_stick_channels);
        m.integer(ht, "ht", "ramp_ms", c.ramp_ms, 0, 65535);
        m.integer(ht, "ht", "sbus_timeout_ms", c.sbus_timeout_ms, 0, 65535);
        m.integer(ht, "ht", "sbus_hold_ms", c.sbus_hold_ms, 0, 65535);
        m.boolean(ht, "ht", "pitch_freeze", c.pitch_freeze);
        JsonObjectConst axes = ht["axes"];
        if (!axes.isNull()) {
            for (int i = 0; i < kNumAxes; i++) {
                JsonObjectConst a = axes[kAxisNames[i]];
                if (a.isNull()) continue;
                AxisCfg& x = c.axis[i];
                char p[32];
                snprintf(p, sizeof(p), "ht.axes.%s", kAxisNames[i]);
                m.boolean(a, p, "enabled", x.enabled);
                m.integer(a, p, "source_sbus_ch", x.source_sbus_ch, 0, 255);
                m.integer(a, p, "target_crsf_ch", x.target_crsf_ch, 0, 255);
                m.integer(a, p, "in_min", x.in_min, 0, 65535);
                m.integer(a, p, "in_center", x.in_center, 0, 65535);
                m.integer(a, p, "in_max", x.in_max, 0, 65535);
                m.boolean(a, p, "reverse", x.reverse);
                m.boolean(a, p, "edge_hold", x.edge_hold);
                m.real(a, p, "deadband", x.deadband);
                m.real(a, p, "expo", x.expo);
                m.real(a, p, "gain", x.gain);
                m.integer(a, p, "out_min", x.out_min, 0, 65535);
                m.integer(a, p, "out_center", x.out_center, 0, 65535);
                m.integer(a, p, "out_max", x.out_max, 0, 65535);
                m.integer(a, p, "park_offset", x.park_offset, -32768, 32767);
            }
        }
    }

    JsonObjectConst sw = root["switches"];
    if (!sw.isNull()) {
        m.sw(sw, "recenter", c.sw_recenter);
        m.sw(sw, "disable", c.sw_disable);
        JsonObjectConst off = sw["disable"]["offset"];
        if (!off.isNull())
            for (int i = 0; i < kNumAxes; i++)
                m.integer(off, "switches.disable.offset", kAxisNames[i], c.lock_offset[i], -32768, 32767);
        m.sw(sw, "arm", c.sw_arm);
        m.boolean(sw, "switches", "arm_use_fm_hint", c.arm_use_fm_hint);
    }

    JsonObjectConst w = root["wifi"];
    if (!w.isNull()) {
        m.str(w, "wifi", "ssid", c.wifi.ssid, sizeof(c.wifi.ssid));
        m.str(w, "wifi", "password", c.wifi.password, sizeof(c.wifi.password));
        m.integer(w, "wifi", "channel", c.wifi.channel, 0, 255);
        m.real(w, "wifi", "tx_power_dbm", c.wifi.tx_power_dbm);
        m.integer(w, "wifi", "on_delay_ms", c.wifi.on_delay_ms, 0, 65535);
        m.boolean(w, "wifi", "idle_off", c.wifi.idle_off);
        m.integer(w, "wifi", "idle_off_s", c.wifi.idle_off_s, 0, 65535);
        m.boolean(w, "wifi", "stay_on_armed", c.wifi.stay_on_armed);
    }
}

// ---------------------------------------------------------------------------
// Migration hook. Each step upgrades version N to N+1.
// v0 = documents written before the schema field existed (layout identical to v1).
static bool migrateStep(JsonDocument& doc, int from) {
    switch (from) {
        case 0:
            // Nothing to transform; v1 introduced the "schema" field only.
            return true;
        case 1: {
            // v2: switch threshold + invert -> Betaflight-style range.
            // "value > t" -> [t+1, 2100]; inverted "value <= t" -> [900, t].
            JsonObject sw = doc["switches"];
            if (sw.isNull()) return true;
            static const char* const kNames[] = {"recenter", "disable", "arm"};
            for (const char* n : kNames) {
                JsonObject s = sw[n];
                if (s.isNull() || s["threshold"].isNull()) continue;
                int t = s["threshold"] | 1500;
                bool inv = s["invert"] | false;
                if (s["min"].isNull() && s["max"].isNull()) {
                    s["min"] = inv ? (int)kSwitchRangeMin : t + 1;
                    s["max"] = inv ? t : (int)kSwitchRangeMax;
                }
                s.remove("threshold");
                s.remove("invert");
            }
            return true;
        }
        default:
            return false;
    }
}

bool migrate(JsonDocument& doc) {
    int v = doc["schema"] | 0;
    if (v > kConfigSchemaVersion || v < 0) return false;
    while (v < kConfigSchemaVersion) {
        if (!migrateStep(doc, v)) return false;
        v++;
    }
    doc["schema"] = kConfigSchemaVersion;
    return true;
}

bool configFromJsonText(const char* text, size_t len, Config& out, ValidationResult& errs) {
    JsonDocument doc;
    DeserializationError de = deserializeJson(doc, text, len);
    if (de) {
        errs.add("", "JSON parse error: %s", de.c_str());
        return false;
    }
    if (!doc.is<JsonObject>()) {
        errs.add("", "expected a JSON object");
        return false;
    }
    if (!migrate(doc)) {
        errs.add("schema", "unsupported config schema version");
        return false;
    }
    Config c = defaultConfig();
    mergeJson(doc.as<JsonVariantConst>(), c, errs);
    if (!errs.ok()) return false;
    validateInto(c, errs);
    if (!errs.ok()) return false;
    out = c;
    return true;
}

bool configEquals(const Config& a, const Config& b) {
    JsonDocument da, db;
    toJson(a, da.to<JsonObject>());
    toJson(b, db.to<JsonObject>());
    size_t na = measureJson(da), nb = measureJson(db);
    if (na != nb) return false;
    char* sa = (char*)malloc(na + 1);
    char* sb = (char*)malloc(nb + 1);
    bool eq = false;
    if (sa && sb) {
        serializeJson(da, sa, na + 1);
        serializeJson(db, sb, nb + 1);
        eq = memcmp(sa, sb, na) == 0;
    }
    free(sa);
    free(sb);
    return eq;
}

}  // namespace htb
