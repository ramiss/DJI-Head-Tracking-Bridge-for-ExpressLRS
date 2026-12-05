// USB CDC glue (core 0): CLI, debug log, and the passthrough pump.
#pragma once

#include <stdint.h>

#ifndef HTB_DIAG
#define HTB_DIAG 0  // 1 = bring-up build (hardware USB-Serial/JTAG, verbose)
#endif

namespace htb {
namespace usb {

void begin();

// Debug log; silent unless enabled with "log on" (stray text would confuse
// the ELRS flashing tools). Never call from core 1.
void log(const char* fmt, ...);
bool logEnabled();

bool passthroughActive();
// Request exit from passthrough (web UI); reboots the device.
void requestPassthroughExit();

// Increments every pass of the USB task loop (supervisor's passthrough watchdog).
uint32_t heartbeat();

}  // namespace usb
}  // namespace htb
