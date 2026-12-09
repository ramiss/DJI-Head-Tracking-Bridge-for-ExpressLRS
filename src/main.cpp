// HT-Bridge firmware entry point.
//
// Core 1: the bridge loop only (bridge_core.cpp).
// Core 0: everything else (Wi-Fi, web, USB CLI/passthrough, supervisor).
#include <Arduino.h>
#include <WiFi.h>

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

#if HTB_DIAG
// Bring-up trace straight to the hardware USB-Serial/JTAG port.
#define DIAG(...) Serial.printf("[diag %lu ms] ", (unsigned long)millis()), Serial.printf(__VA_ARGS__), Serial.print("\r\n")
#else
#define DIAG(...) ((void)0)
#endif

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
#if HTB_LED_RGB
    // Addressable RGB LED (WS2812): colour shows the mode, the blink pattern is
    // the same as the plain LED. Written only on change (RMT transfer).
    uint32_t rgb = !on ? 0 : s.passthrough ? 0x0000FF : s.safe_mode ? 0xFF0000 : 0x00FF00;
    static uint32_t last = 0xFFFFFFFF;
    if (rgb != last) {
        last = rgb;
        rgbLedWrite(PIN_LED, ((rgb >> 16) & 0xFF) * HTB_LED_BRIGHTNESS / 255,
                    ((rgb >> 8) & 0xFF) * HTB_LED_BRIGHTNESS / 255, (rgb & 0xFF) * HTB_LED_BRIGHTNESS / 255);
    }
#else
    digitalWrite(PIN_LED, on ? LOW : HIGH);
#endif
}

static void systemTask(void*) {
#ifdef PIN_LED_POWER
    pinMode(PIN_LED_POWER, OUTPUT);  // RGB LED supply switch (QT Py: GPIO38)
    digitalWrite(PIN_LED_POWER, HIGH);
#endif
#if HTB_LED_RGB
    rgbLedWrite(PIN_LED, 0, 0, 0);
#else
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);
#endif
    DIAG("system task on core %d", xPortGetCoreID());
    usb::begin();
    DIAG("usb begun");
    supervisor::start();
    DIAG("supervisor started");
    wifi::begin(cfgmgr::current());
    DIAG("wifi begun (AP comes on ~2 s after boot with no ELRS link)");
    web::begin();
    DIAG("web begun");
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
            static uint8_t tdiv = 0;
            if ((tdiv++ & 3) == 0) status::tickTemperature();  // every 2 s
        }
#if HTB_DIAG
        static uint32_t last_diag = 0;
        if (now - last_diag >= 2000) {
            last_diag = now;
            LiveSnapshot d;
            bool ok = bridge::readSnapshot(d);
            DIAG("alive: bridge=%s loops=%lu link=%d armed=%d sbus_frames=%lu rx_bytes=%lu fault=%u wifi=%s ssid=%s clients=%d heap=%u stall_max=%lums",
                 ok ? "ok" : "NO SNAPSHOT", ok ? (unsigned long)d.loop_iterations : 0ul, ok ? d.link_up : -1,
                 ok ? d.armed : -1, ok ? (unsigned long)d.sbus_frames : 0ul, ok ? (unsigned long)d.rx2fc.bytes : 0ul,
                 ok ? d.fault_code : 0, wifi::isOn() ? "ON" : "off", wifi::ssid(), wifi::clientCount(),
                 (unsigned)ESP.getFreeHeap(), (unsigned long)supervisor::maxObservedStallMs());
            if (wifi::isOn())
                DIAG("wifi: mode=%d ch=%d txpower=%.1f dBm ip=%s mac=%s", (int)WiFi.getMode(), (int)WiFi.channel(),
                     WiFi.getTxPower() / 4.0f, WiFi.softAPIP().toString().c_str(), WiFi.softAPmacAddress().c_str());
        }
#endif
    }
}

void setup() {
    // setup() runs in the Arduino loop task on core 1. Raise it to the bridge
    // priority so creating the bridge task does not preempt us before we have
    // handed everything else to core 0.
    vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
    // Hardware watchdog first: from here on, a hang anywhere before or in the
    // bridge loop resets the chip (8 s during boot, 0.5 s once the loop runs).
    bridge::armBootWatchdog();
#if HTB_DIAG
    Serial.begin(115200);
    delay(1500);  // give the host time to open the port
    DIAG("HT-Bridge diagnostic build, setup start, esp_reset_reason=%d", (int)esp_reset_reason());
#else
    esp_log_level_set("*", ESP_LOG_NONE);  // nothing unsolicited on any console
#endif

    // Reset bookkeeping first: why did we restart, and is this safe mode?
    BootInfo boot = supervisor::bootInit();
    DIAG("boot record: last=%s consecutive=%u safe_mode=%d", reasonName(boot.last), boot.consecutive, boot.safe_mode);

    Config cfg;
    store::LoadResult how;
    // Safe mode does not touch flash: it runs the config that was running
    // before the restarts (RTC copy). Only without a usable copy is NVS read.
    if (boot.safe_mode && store::rtcLoad(cfg))
        how = store::LoadResult::RtcCopy;
    else
        how = store::load(cfg);
    // Core 1 faults (and the chip restarts) on a config that fails its runtime
    // guards, safe mode included. A stored config like that would therefore
    // restart the bridge forever: run on defaults instead. (Validated configs
    // always pass the guards; this only covers a future mismatch.)
    if (!runtimeGuardsOk(cfg)) {
        cfg = defaultConfig();
        how = store::LoadResult::CorruptUsedDefaults;
    }
    cfgmgr::begin(cfg, how);  // also keeps the RTC copy up to date
    DIAG("config loaded (%d)", (int)how);

    // Bridge first, before Wi-Fi: UARTs + core-1 busy loop.
    bridge::start(cfg, boot.safe_mode);
    disableCore1WDT();
    DIAG("bridge started");

    xTaskCreatePinnedToCore(systemTask, "system", 8192, nullptr, 5, nullptr, 0);
    vTaskDelete(nullptr);  // nothing else ever runs on core 1
}

void loop() { vTaskDelete(nullptr); }
