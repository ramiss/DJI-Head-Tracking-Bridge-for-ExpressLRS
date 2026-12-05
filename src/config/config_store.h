// NVS persistence of the config as a versioned JSON blob (Preferences).
#pragma once

#include "config/config_model.h"

namespace htb {
namespace store {

enum class LoadResult { Loaded, Defaults, CorruptUsedDefaults, RtcCopy };

LoadResult load(Config& out);

// Copy of the running config in RTC memory: survives restarts (not power
// cycles) and needs no flash access. Safe mode boots from it, so a crash while
// reading flash cannot keep the bridge from starting.
void rtcSave(const Config& c);
bool rtcLoad(Config& out);  // false if missing, damaged or not valid
bool save(const Config& c);
bool erase();

}  // namespace store
}  // namespace htb
