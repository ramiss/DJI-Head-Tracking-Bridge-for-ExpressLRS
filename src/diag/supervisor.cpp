#include "diag/supervisor.h"

#include <Arduino.h>
#include <atomic>

#include "board_pins.h"
#include "bridge/bridge_core.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "usb/usb_mgr.h"

namespace htb {
namespace supervisor {

static std::atomic<int> s_flash_guards{0};
static std::atomic<bool> s_armed_latched{false};
static volatile uint32_t s_max_stall = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

RTC_NOINIT_ATTR static BootRecord s_rec;
static BootInfo s_boot{Reason::Unknown, 0, false, false};
static portMUX_TYPE s_restart_mux = portMUX_INITIALIZER_UNLOCKED;

void flashBegin() {
    portENTER_CRITICAL(&s_mux);
    s_flash_guards.store(s_flash_guards.load() + 1);
    portEXIT_CRITICAL(&s_mux);
    bridge::watchdogLong(true);  // core 1 is parked during flash writes: no feeding
}

void flashEnd() {
    bool was = false;
    portENTER_CRITICAL(&s_mux);
    if (s_flash_guards.load() > 0) {
        s_flash_guards.store(s_flash_guards.load() - 1);
        was = true;
    }
    portEXIT_CRITICAL(&s_mux);
    if (was) bridge::watchdogLong(false);
}

FlashGuard::FlashGuard() { flashBegin(); }
FlashGuard::~FlashGuard() { flashEnd(); }

void setArmedLatched(bool v) { s_armed_latched.store(v); }
bool armedLatched() { return s_armed_latched.load(); }
uint32_t maxObservedStallMs() { return s_max_stall; }

// Runs inside every esp_restart() (ours or a library's): keep the FC pad
// idle-high through the reset. bridge::start() releases the hold.
static void onShutdown() {
    bridge::silenceFcOutput();
    gpio_hold_en((gpio_num_t)PIN_FC_CRSF_OUT);
}

static HwReset hwReset() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return HwReset::PowerOn;
        case ESP_RST_SW: return HwReset::Software;
        case ESP_RST_PANIC:
        case ESP_RST_CPU_LOCKUP: return HwReset::Panic;
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT: return HwReset::Watchdog;
        case ESP_RST_BROWNOUT:
        case ESP_RST_PWR_GLITCH: return HwReset::Brownout;
        default: return HwReset::Other;
    }
}

BootInfo bootInit() {
    s_boot = bootRecordUpdate(s_rec, hwReset());
    esp_register_shutdown_handler(onShutdown);
    return s_boot;
}

BootInfo bootInfo() { return s_boot; }

void restart(Reason why) {
    bridge::silenceFcOutput();  // first, before anything that could stall
    portENTER_CRITICAL(&s_restart_mux);
    bootRecordSetPending(s_rec, why);
    portEXIT_CRITICAL(&s_restart_mux);
    esp_restart();
}

// The task watchdog (core-0 idle task starved for 5 s) resets the chip only
// while disarmed. While armed, a stuck Wi-Fi/web/USB task is not worth an RC
// blackout: core 1 does not depend on core 0 (it has its own RTC watchdog).
static void setTaskWdtPanic(bool panic) {
    esp_task_wdt_config_t c = {};
    c.timeout_ms = CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000u;
    c.idle_core_mask = 1u << 0;  // core 0 idle task only (core 1 never idles)
    c.trigger_panic = panic;
    esp_task_wdt_reconfigure(&c);
}

static void task(void*) {
    while (!bridge::started()) vTaskDelay(pdMS_TO_TICKS(5));
    StallMeter core1(10);  // a frozen core 0 is not evidence of a core-1 hang
    core1.reset(bridge::heartbeat());
    PtWatchdog ptw;
    bool healthy_cleared = s_boot.safe_mode;  // never leave safe mode on uptime alone
    int twdt_panic = -1;
    uint32_t last_ms = millis();
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
        uint32_t now = millis();
        uint32_t el = now - last_ms;
        last_ms = now;

        // 1. Core-1 fault: FC output already silenced by core 1.
        uint32_t f = bridge::faultCode();
        if (f) restart((Reason)f);

        // 2. Core-1 stall.
        uint32_t stall = core1.update(bridge::heartbeat(), el);
        if (stall > s_max_stall) s_max_stall = stall;
        uint32_t limit = s_flash_guards.load() > 0 ? kStallLimitFlashMs : kStallLimitMs;
        if (stall > limit) restart(Reason::Core1Stall);

        // 3. Receiver passthrough watchdog.
        if (bridge::passthroughActive()) {
            if (!ptw.active()) ptw.start(usb::heartbeat());
            uint32_t idle = 0;
            LiveSnapshot s;
            if (bridge::readSnapshot(s) && s.passthrough) idle = s.uptime_ms - s.pt_last_to_rx_ms;
            Reason r = ptw.update(el, usb::heartbeat(), idle);
            if (r != Reason::None) restart(r);
        }

        // 4. Task watchdog policy follows the arm state.
        {
            const bool armed = bridge::armView().armed || s_armed_latched.load();
            if (twdt_panic != (armed ? 0 : 1)) {
                twdt_panic = armed ? 0 : 1;
                setTaskWdtPanic(!armed);
            }
        }

        // 5. Healthy for a while: forget earlier fault restarts.
        if (!healthy_cleared && now >= kHealthyUptimeMs) {
            healthy_cleared = true;
            portENTER_CRITICAL(&s_restart_mux);
            bootRecordClearConsecutive(s_rec);
            portEXIT_CRITICAL(&s_restart_mux);
        }
    }
}

void start() { xTaskCreatePinnedToCore(task, "supervisor", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 0); }

}  // namespace supervisor
}  // namespace htb
