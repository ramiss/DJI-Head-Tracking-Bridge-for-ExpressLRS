#include "config/config_store.h"

#include <Preferences.h>

#include "esp_attr.h"
#include "esp_rom_crc.h"

namespace htb {
namespace store {

static const char* kNs = "htb";
static const char* kKey = "cfg";

namespace {
struct RtcCopy {
    uint32_t magic;
    uint32_t crc;
    Config cfg;
};
constexpr uint32_t kRtcMagic = 0x48544243u;  // "HTBC"
static_assert(sizeof(RtcCopy) <= 2048, "RTC config copy too large");
RTC_NOINIT_ATTR RtcCopy s_rtc;

uint32_t crcOf(const Config& c) { return esp_rom_crc32_le(0, (const uint8_t*)&c, sizeof(Config)); }
}  // namespace

void rtcSave(const Config& c) {
    s_rtc.magic = 0;  // invalid while being written
    s_rtc.cfg = c;
    s_rtc.crc = crcOf(s_rtc.cfg);
    s_rtc.magic = kRtcMagic;
}

bool rtcLoad(Config& out) {
    if (s_rtc.magic != kRtcMagic || s_rtc.crc != crcOf(s_rtc.cfg)) return false;
    Config c = s_rtc.cfg;
    if (!validate(c).ok() || !runtimeGuardsOk(c)) return false;
    out = c;
    return true;
}

LoadResult load(Config& out) {
    Preferences p;
    if (!p.begin(kNs, true)) {
        out = defaultConfig();
        return LoadResult::Defaults;
    }
    String s = p.isKey(kKey) ? p.getString(kKey, "") : String();
    p.end();
    if (s.length() == 0) {
        out = defaultConfig();
        return LoadResult::Defaults;
    }
    ValidationResult errs;
    Config c;
    if (!configFromJsonText(s.c_str(), s.length(), c, errs)) {
        out = defaultConfig();
        return LoadResult::CorruptUsedDefaults;
    }
    out = c;
    return LoadResult::Loaded;
}

bool save(const Config& c) {
    JsonDocument d;
    toJson(c, d.to<JsonObject>());
    String s;
    serializeJson(d, s);
    Preferences p;
    if (!p.begin(kNs, false)) return false;
    size_t n = p.putString(kKey, s);
    p.end();
    return n == s.length();
}

bool erase() {
    Preferences p;
    if (!p.begin(kNs, false)) return false;
    bool ok = p.clear();
    p.end();
    return ok;
}

}  // namespace store
}  // namespace htb
