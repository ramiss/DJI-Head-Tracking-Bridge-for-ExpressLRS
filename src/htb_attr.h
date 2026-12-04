// Placement attributes shared by pure-C++ modules.
//
// On the ESP32 the core-1 bridge path (and everything it calls) is placed in
// IRAM/DRAM so it executes without flash-cache misses. On the host (native
// tests) these expand to nothing.
#pragma once

#if defined(ESP_PLATFORM) && !defined(HTB_NATIVE)
#include "esp_attr.h"
#define HTB_IRAM IRAM_ATTR
#define HTB_DRAM DRAM_ATTR
#else
#define HTB_IRAM
#define HTB_DRAM
#endif
