// Core-0 owner of the editable configuration. All paths (web API, import,
// USB CLI) go through here so they share merge + validation + publish.
#pragma once

#include <ArduinoJson.h>

#include "config/config_model.h"
#include "config/config_store.h"

namespace htb {
namespace cfgmgr {

void begin(const Config& initial, store::LoadResult how);

Config current();
bool dirty();  // current != last saved
store::LoadResult loadResult();

// Merge partial JSON onto the current config, validate, publish live.
// On failure nothing changes and errs explains why.
bool applyJson(JsonVariantConst partial, ValidationResult& errs);
// Replace with a complete document (import): parse, migrate, validate, publish.
bool importText(const char* text, size_t len, ValidationResult& errs);

// Persist current config. Refused while armed (flash writes stall core 1).
bool save(char* err, size_t err_len);
// Erase NVS (caller reboots).
bool factoryReset(char* err, size_t err_len);

void writeErrors(const ValidationResult& r, JsonObject out);

}  // namespace cfgmgr
}  // namespace htb
