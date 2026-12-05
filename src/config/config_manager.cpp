#include "config/config_manager.h"

#include <Arduino.h>

#include "bridge/bridge_core.h"
#include "diag/supervisor.h"

namespace htb {
namespace cfgmgr {

static SemaphoreHandle_t s_mtx;
static Config s_current;
static Config s_saved;
static store::LoadResult s_how;

struct Lock {
    Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(s_mtx); }
};

void begin(const Config& initial, store::LoadResult how) {
    s_mtx = xSemaphoreCreateMutex();
    s_current = initial;
    s_saved = initial;
    s_how = how;
    store::rtcSave(initial);
}

Config current() {
    Lock l;
    return s_current;
}

bool dirty() {
    Config a, b;
    {
        Lock l;
        a = s_current;
        b = s_saved;
    }
    return !configEquals(a, b);
}

store::LoadResult loadResult() { return s_how; }

static bool commit(const Config& c, ValidationResult& errs) {
    validateInto(c, errs);  // errs is empty here (callers stop on earlier errors)
    if (!errs.ok()) return false;
    if (!runtimeGuardsOk(c)) {  // core 1 would fault and restart on it: never publish
        errs.add("", "config rejected by the bridge's runtime guards");
        return false;
    }
    if (!bridge::publishConfig(c)) {
        errs.add("", "bridge did not accept the new config (busy), try again");
        return false;
    }
    s_current = c;
    store::rtcSave(c);
    return true;
}

bool applyJson(JsonVariantConst partial, ValidationResult& errs) {
    Lock l;
    Config c = s_current;
    mergeJson(partial, c, errs);
    if (!errs.ok()) return false;
    return commit(c, errs);
}

bool importText(const char* text, size_t len, ValidationResult& errs) {
    Config c;
    if (!configFromJsonText(text, len, c, errs)) return false;
    Lock l;
    return commit(c, errs);
}

static bool armedNow() {
    bridge::ArmView v = bridge::armView();
    return v.armed || supervisor::armedLatched();
}

bool save(char* err, size_t n) {
    if (armedNow()) {
        snprintf(err, n, "refused while armed");
        return false;
    }
    if (bridge::passthroughActive()) {  // a flash write would stall the receiver flashing
        snprintf(err, n, "refused during passthrough");
        return false;
    }
    Config c = current();
    supervisor::FlashGuard g;
    if (!store::save(c)) {
        snprintf(err, n, "NVS write failed");
        return false;
    }
    Lock l;
    s_saved = c;
    return true;
}

bool factoryReset(char* err, size_t n) {
    if (armedNow()) {
        snprintf(err, n, "refused while armed");
        return false;
    }
    if (bridge::passthroughActive()) {
        snprintf(err, n, "refused during passthrough");
        return false;
    }
    supervisor::FlashGuard g;
    if (!store::erase()) {
        snprintf(err, n, "NVS erase failed");
        return false;
    }
    return true;
}

void writeErrors(const ValidationResult& r, JsonObject out) {
    out["ok"] = r.ok();
    JsonArray a = out["errors"].to<JsonArray>();
    for (int i = 0; i < r.count; i++) {
        JsonObject e = a.add<JsonObject>();
        e["field"] = r.errors[i].field;
        e["msg"] = r.errors[i].msg;
    }
}

}  // namespace cfgmgr
}  // namespace htb
