#include "diag/supervisor.h"

#include <Arduino.h>
#include <atomic>

#include "bridge/bridge_core.h"

namespace htb {
namespace supervisor {

static std::atomic<int> s_flash_guards{0};
static std::atomic<bool> s_armed_latched{false};
static volatile uint32_t s_max_stall = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void flashBegin() {
    portENTER_CRITICAL(&s_mux);
    s_flash_guards.store(s_flash_guards.load() + 1);
    portEXIT_CRITICAL(&s_mux);
}

void flashEnd() {
    portENTER_CRITICAL(&s_mux);
    if (s_flash_guards.load() > 0) s_flash_guards.store(s_flash_guards.load() - 1);
    portEXIT_CRITICAL(&s_mux);
}

FlashGuard::FlashGuard() { flashBegin(); }
FlashGuard::~FlashGuard() { flashEnd(); }

void setArmedLatched(bool v) { s_armed_latched.store(v); }
bool armedLatched() { return s_armed_latched.load(); }
uint32_t maxObservedStallMs() { return s_max_stall; }

static void task(void*) {
    while (!bridge::started()) vTaskDelay(pdMS_TO_TICKS(5));
    uint32_t last_hb = bridge::heartbeat();
    uint32_t last_ms = millis();
    uint32_t stall = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
        uint32_t now = millis();
        uint32_t el = now - last_ms;
        last_ms = now;
        if (el > 10) el = 10;  // a frozen core 0 is not evidence of a core-1 hang
        uint32_t hb = bridge::heartbeat();
        if (hb == last_hb) {
            stall += el;
        } else {
            last_hb = hb;
            stall = 0;
        }
        if (stall > s_max_stall) s_max_stall = stall;
        uint32_t limit = s_flash_guards.load() > 0 ? kStallLimitFlashMs : kStallLimitMs;
        if (stall > limit) esp_restart();
    }
}

void start() { xTaskCreatePinnedToCore(task, "supervisor", 3072, nullptr, configMAX_PRIORITIES - 2, nullptr, 0); }

}  // namespace supervisor
}  // namespace htb
