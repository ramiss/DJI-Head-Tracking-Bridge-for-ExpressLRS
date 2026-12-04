#include "config/config_store.h"

#include <Preferences.h>

namespace htb {
namespace store {

static const char* kNs = "htb";
static const char* kKey = "cfg";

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
