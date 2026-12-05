// Wi-Fi access point (no captive portal), switched by WifiPolicy (core 0).
#pragma once

#include <stdint.h>

#include "config/config_model.h"

namespace htb {
namespace wifi {

void begin(const Config& c);
void loop();  // ~every 10 ms from the system task

bool isOn();
uint32_t forcedRemainingMs();
uint32_t idleOffRemainingMs();  // 0 = idle timeout not counting
int clientCount();
const char* ssid();

}  // namespace wifi
}  // namespace htb
