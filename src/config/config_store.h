// NVS persistence of the config as a versioned JSON blob (Preferences).
#pragma once

#include "config/config_model.h"

namespace htb {
namespace store {

enum class LoadResult { Loaded, Defaults, CorruptUsedDefaults };

LoadResult load(Config& out);
bool save(const Config& c);
bool erase();

}  // namespace store
}  // namespace htb
