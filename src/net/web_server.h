// HTTP API + WebSocket live push (core 0, AsyncTCP).
#pragma once

#include <stdint.h>

#include "diag/fault.h"

namespace htb {
namespace web {

void begin();
void loop();  // from the system task: 20 Hz WS push, cleanup, deferred reboot

void scheduleReboot(uint32_t delay_ms, Reason why);

}  // namespace web
}  // namespace htb
