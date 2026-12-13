#pragma once

// HTB_FW_VERSION comes from the release tag (CI) or `git describe` (local
// builds), written to include/fw_version_gen.h by tools/pio_tasks.py.
#if defined(__has_include)
#if __has_include("fw_version_gen.h")
#include "fw_version_gen.h"
#endif
#endif

#ifndef HTB_FW_VERSION
#define HTB_FW_VERSION "1.0.0"
#endif
#define HTB_FW_NAME "HT-Bridge"
