// HT-Bridge firmware entry point.
//
// Core 1: the bridge loop only (bridge_core.cpp).
// Core 0: everything else (Wi-Fi, web, USB CLI/passthrough, supervisor).
#include <Arduino.h>

#include "board_pins.h"
#include "bridge/bridge_core.h"
#include "config/config_manager.h"
#include "config/config_store.h"
#include "diag/status_json.h"
#include "diag/supervisor.h"
#include "esp_log.h"
#include "net/web_server.h"
#include "net/wifi_mgr.h"
#include "usb/usb_mgr.h"

using namespace htb;

// User LED (active low):
//   fast blink (100 ms)  passthrough active
//   solid on             ELRS link up and SBUS frames arriving
//   slow blink (1 s)     ELRS link up, no SBUS
//   short flash every 2 s  no ELRS link
//   double flash every 2 s safe mode (HT forced off after repeated fault restarts)
static void updateLed(uint32_t now) {
    LiveSnapshot s;
    if (!bridge::readSnapshot(s)) return;
    bool on;
    uint32_t ph = now % 2000;
    if (s.passthrough)
        on = (now / 100) & 1;
    else if (s.safe_mode)
        on = ph < 60 || (ph >= 200 && ph < 260);
    else if (s.link_up && s.sbus_last_age_ms < 200)
        on = true;
    else if (s.link_up)
        on = (now / 500) & 1;
    else
        on = ph < 60;
    digitalWrite(PIN_LED, on ? LOW : HIGH);
}

static void systemTask(void*) {
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);
    usb::begin();
    supervisor::start();
    wifi::begin(cfgmgr::current());
    web::begin();
    LiveSnapshot s;
    if (bridge::readSnapshot(s)) usb::log("bridge up %lu us after boot", (unsigned long)s.boot_to_bridge_us);
    BootInfo bi = supervisor::bootInfo();
    usb::log("last reset: %s (consecutive fault restarts: %u)%s", reasonName(bi.last), bi.consecutive,
             bi.safe_mode ? " -> SAFE MODE, head tracking off" : "");

    uint32_t last_rates = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        wifi::loop();
        web::loop();
        uint32_t now = millis();
        updateLed(now);
        if (now - last_rates >= 500) {
            last_rates = now;
            status::tickRates();
        }
    }
}

void setup() {
    // setup() runs in the Arduino loop task on core 1. Raise it to the bridge
    // priority so creating the bridge task does not preempt us before we have
    // handed everything else to core 0.
    vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
    esp_log_level_set("*", ESP_LOG_NONE);  // nothing unsolicited on any console

    // Reset bookkeeping first: why did we restart, and is this safe mode?
    BootInfo boot = supervisor::bootInit();

    Config cfg;
    store::LoadResult how = store::load(cfg);
    cfgmgr::begin(cfg, how);

    // Bridge first, before Wi-Fi: UARTs + core-1 busy loop.
    bridge::start(cfg, boot.safe_mode);
    disableCore1WDT();

    xTaskCreatePinnedToCore(systemTask, "system", 8192, nullptr, 5, nullptr, 0);
    vTaskDelete(nullptr);  // nothing else ever runs on core 1
}

void loop() { vTaskDelete(nullptr); }
