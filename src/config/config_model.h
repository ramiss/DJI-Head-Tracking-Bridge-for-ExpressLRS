// Configuration model, defaults, JSON (de)serialisation, migration and
// validation. Pure C++ (ArduinoJson only) so it is shared by the web API,
// import, the USB CLI and the host unit tests.
#pragma once

#include <ArduinoJson.h>
#include <stddef.h>
#include <stdint.h>

namespace htb {

constexpr int kConfigSchemaVersion = 2;  // v2: switches use channel ranges
constexpr int kNumAxes = 3;
constexpr int kNumChannels = 16;

enum Axis : uint8_t { AXIS_PITCH = 0, AXIS_YAW = 1, AXIS_ROLL = 2 };
extern const char* const kAxisNames[kNumAxes];

enum class BridgeMode : uint8_t { CutThrough = 0, StoreForward = 1 };

extern const uint32_t kCrsfBauds[];
extern const size_t kNumCrsfBauds;
extern const float kTxPowersDbm[];
extern const size_t kNumTxPowers;

// Betaflight-style mode range: active while the channel is within
// [min_us, max_us] (inclusive; the value is clamped to 900..2100 first).
// Several switches may share one channel (e.g. a 3-position switch).
constexpr uint16_t kSwitchRangeMin = 900;
constexpr uint16_t kSwitchRangeMax = 2100;
struct SwitchCfg {
    uint8_t ch;       // 1..16, 0 = none
    uint16_t min_us;  // 900..2100
    uint16_t max_us;  // 900..2100, > min_us
};

struct AxisCfg {
    bool enabled;
    uint8_t source_sbus_ch;  // 1..16
    uint8_t target_crsf_ch;  // 1..16, 0 = none
    uint16_t in_min, in_center, in_max;     // us
    bool reverse;
    float deadband;          // 0..0.2 (fraction of half-range)
    float expo;              // 0..1
    float gain;              // 0.1..3
    uint16_t out_min, out_center, out_max;  // us
    int16_t park_offset;     // us, added to out_center for the park position
    bool edge_hold;          // hold at the edge when the O4 value flips to the other end
};

struct WifiCfg {
    char ssid[33];        // empty = auto "HTBridge-XXXX"
    char password[64];    // empty = open AP, else 8..63 chars
    uint8_t channel;      // 1..13
    float tx_power_dbm;   // one of kTxPowersDbm
    uint16_t on_delay_ms; // Wi-Fi back on after this long disarmed
    bool idle_off;        // turn Wi-Fi off after idle_off_s with no client (default off)
    uint16_t idle_off_s;  // 30..3600
    bool stay_on_armed;   // keep an AP that is on when arming (default off)
};

struct Config {
    // Link / serial
    uint32_t crsf_baud;   // both CRSF UARTs (equal baud is required by cut-through)
    BridgeMode bridge_mode;
    bool sbus_fast;       // 200000 baud instead of 100000

    // Head tracking
    bool ht_enabled;            // global master; false = pure transparent bridge
    bool allow_stick_channels;  // permit targets on CH1..4
    uint16_t ramp_ms;           // park blend time, full scale
    uint16_t sbus_timeout_ms;
    uint16_t sbus_hold_ms;
    // Freeze yaw and roll while pitch is beyond its input min/max (the goggles'
    // yaw/roll flip near the pitch extremes).
    bool pitch_freeze;
    AxisCfg axis[kNumAxes];

    // Switches
    SwitchCfg sw_recenter;
    SwitchCfg sw_disable;  // "Lock center": every axis ramps to 1500 + lock_offset
    SwitchCfg sw_arm;
    int16_t lock_offset[kNumAxes];  // us, -500..500, added to 1500 while lock center is active
    bool arm_use_fm_hint;

    WifiCfg wifi;
};

Config defaultConfig();

// ---- Validation ----------------------------------------------------------
struct ValidationError {
    char field[48];
    char msg[96];
};

struct ValidationResult {
    static constexpr int kMax = 24;
    int count = 0;
    ValidationError errors[kMax];
    bool ok() const { return count == 0; }
    void add(const char* field, const char* fmt, ...);
    bool has(const char* field) const;  // for tests
};

// Validates every field and every safety guard. Shared by web, import and CLI.
ValidationResult validate(const Config& c);
// Same, into the caller's result (avoids a 3.4 KB copy on small task stacks).
void validateInto(const Config& c, ValidationResult& r);

// Allocation-free re-check of the safety-relevant subset of validate(), run
// by core 1 on every config it adopts (belt and braces against memory
// corruption or a bypassed validate()). IRAM-resident on the target.
bool runtimeGuardsOk(const Config& c);

// ---- JSON ----------------------------------------------------------------
void toJson(const Config& c, JsonObject out);

// Merges fields present in `in` into `inout`. Missing fields keep their
// current value. Wrong types are reported in `errs` (and the field is left
// unchanged). Does not run validate().
void mergeJson(JsonVariantConst in, Config& inout, ValidationResult& errs);

// Upgrades a stored/imported document to kConfigSchemaVersion in place.
// Returns false if the document is from a newer (unknown) schema.
bool migrate(JsonDocument& doc);

// Full pipeline used by NVS load and import: parse, migrate, merge onto
// defaults, validate. Returns true and fills `out` only if valid.
bool configFromJsonText(const char* text, size_t len, Config& out, ValidationResult& errs);

// Serialised compare (avoids float/padding pitfalls of memcmp).
bool configEquals(const Config& a, const Config& b);

bool isValidCrsfBaud(uint32_t baud);
bool isValidTxPower(float dbm);

}  // namespace htb
