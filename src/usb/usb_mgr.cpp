#include "usb/usb_mgr.h"

#include <Arduino.h>
#if !HTB_DIAG
#include <USB.h>
#endif
#include <atomic>
#include <stdarg.h>

#include "bridge/bridge_core.h"
#if !HTB_DIAG
#include "esp32-hal-tinyusb.h"
#endif
#include "config/config_manager.h"
#include "diag/status_json.h"
#include "diag/supervisor.h"
#include "usb/bf_cli.h"
#include "version.h"

#if HTB_DIAG
#if !ARDUINO_USB_MODE
#error "HTB_DIAG builds use the hardware USB-Serial/JTAG (ARDUINO_USB_MODE=1)"
#endif
#elif !ARDUINO_USB_CDC_ON_BOOT || ARDUINO_USB_MODE
#error "HT-Bridge needs TinyUSB CDC: build with -DARDUINO_USB_MODE=0 -DARDUINO_USB_CDC_ON_BOOT=1"
#endif

namespace htb {
namespace usb {

namespace {

std::atomic<bool> s_log{HTB_DIAG ? true : false};
std::atomic<bool> s_pt{false};
std::atomic<bool> s_exit_req{false};
std::atomic<uint32_t> s_heartbeat{0};

SemaphoreHandle_t s_tx_mtx;

// Write through TinyUSB directly: Arduino's USBCDC::write() silently drops
// data unless the host asserts DTR, and passthrough must ignore DTR/RTS.
// Gives up after ~20 ms if the host is not reading (never blocks for long).
#if HTB_DIAG
// Diagnostic build: hardware USB-Serial/JTAG (HWCDC has its own TX timeout).
size_t cdcWrite(const uint8_t* d, size_t n) {
    xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
    size_t done = Serial.write(d, n);
    xSemaphoreGive(s_tx_mtx);
    return done;
}
#else
size_t cdcWrite(const uint8_t* d, size_t n) {
    if (!tud_ready()) return 0;
    xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
    size_t done = 0;
    uint32_t t0 = millis();
    while (done < n) {
        uint32_t room = tud_cdc_n_write_available(0);
        if (room == 0) {
            tud_cdc_n_write_flush(0);
            if (millis() - t0 > 20 || !tud_ready()) break;
            vTaskDelay(1);
            continue;
        }
        uint32_t k = n - done < room ? n - done : room;
        done += tud_cdc_n_write(0, d + done, k);
    }
    tud_cdc_n_write_flush(0);
    xSemaphoreGive(s_tx_mtx);
    return done;
}
#endif

void writeAll(const char* s, size_t n) { cdcWrite((const uint8_t*)s, n); }

class Host : public CliHost {
   public:
    void write(const char* s, size_t n) override { writeAll(s, n); }

    bool passthroughBlockedByArm() override {
        bridge::ArmView v = bridge::armView();
        return v.armed || supervisor::armedLatched();
    }

    bool startPassthrough(uint32_t baud, char* err, size_t n) override {
#if HTB_DIAG
        (void)baud;
        snprintf(err, n, "NOT AVAILABLE IN DIAGNOSTIC BUILD");
        return false;
#else
        // Make sure 1200-baud / DTR patterns cannot reset the S3 while the
        // receiver is being flashed through us.
        Serial.enableReboot(false);
        if (!bridge::enterPassthrough(baud)) {
            Serial.enableReboot(true);
            snprintf(err, n, "BRIDGE DID NOT ENTER PASSTHROUGH");
            return false;
        }
        s_pt.store(true);
        return true;
#endif
    }

    void printStatus() override {
        String s;
        status::buildText(s);
        writeAll(s.c_str(), s.length());
    }

    void printConfig() override {
        JsonDocument d;
        toJson(cfgmgr::current(), d.to<JsonObject>());
        String s;
        serializeJsonPretty(d, s);
        s.replace("\n", "\r\n");
        s += "\r\n";
        writeAll(s.c_str(), s.length());
    }

    void setLog(bool on) override { s_log.store(on); }
    bool logEnabled() override { return s_log.load(); }
    void reboot() override {
        if (passthroughBlockedByArm()) {
            writeAll("reboot refused while armed\r\n", 28);
            return;
        }
        writeAll("rebooting\r\n", 11);
        Serial.flush();
        delay(50);
        supervisor::restart(Reason::UserReboot);
    }
    void selfTest(const char* what) override {
        if (passthroughBlockedByArm()) {
            writeAll("selftest refused while armed\r\n", 30);
            return;
        }
        const char* msg = !strcmp(what, "stall") ? "selftest: freezing bridge loop, expect restart\r\n"
                          : !strcmp(what, "wdt") ? "selftest: bridge stops feeding the hardware watchdog, expect reset in ~0.5 s\r\n"
                          : !strcmp(what, "panic") ? "selftest: crashing core 0, expect panic reset\r\n"
                                                   : "selftest: injecting bridge fault, expect restart\r\n";
        writeAll(msg, strlen(msg));
        Serial.flush();
        delay(50);
        if (!strcmp(what, "wdt"))
            bridge::requestWatchdogSelfTest();
        else if (!strcmp(what, "panic"))
            abort();  // a real crash: panic handler, chip reset (reason: panic)
        else
            bridge::requestSelfTest(!strcmp(what, "stall"));
    }
    const char* firmwareVersion() override { return HTB_FW_VERSION; }
};

Host s_host;
UsbCli s_cli(s_host);

#if !HTB_DIAG
void onCdcEvent(void*, esp_event_base_t, int32_t id, void* data) {
    if (id != ARDUINO_USB_CDC_LINE_CODING_EVENT || !s_pt.load()) return;
    auto* e = (arduino_usb_cdc_event_data_t*)data;
    uint32_t baud = e->line_coding.bit_rate;
    // Follow the host (esptool changes baud after loading its stub).
    // DTR/RTS are ignored; port close/reopen does not exit passthrough.
    if (baud >= 1200 && baud <= 5000000) bridge::setPassthroughBaud(baud);
}

void onUsbEvent(void*, esp_event_base_t, int32_t id, void*) {
    // Bus unmount (unplug / host reset) ends passthrough.
    if (id == ARDUINO_USB_STOPPED_EVENT && s_pt.load()) s_exit_req.store(true);
}

void pump() {
    bridge::PtRing& to_rx = bridge::ptToReceiver();
    bridge::PtRing& from_rx = bridge::ptFromReceiver();
    uint8_t buf[256];
    // USB -> receiver
    size_t room = to_rx.freeSpace();
    int avail = Serial.available();
    if (avail > 0 && room > 0) {
        size_t n = (size_t)avail < sizeof(buf) ? (size_t)avail : sizeof(buf);
        if (n > room) n = room;
        n = Serial.read(buf, n);
        to_rx.pushSome(buf, n);
    }
    // receiver -> USB
    size_t pending = from_rx.available();
    if (pending && tud_ready()) {
        xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
        uint32_t w = tud_cdc_n_write_available(0);
        if (w > 0) {
            size_t n = pending < sizeof(buf) ? pending : sizeof(buf);
            if (n > w) n = w;
            n = from_rx.popSome(buf, n);
            tud_cdc_n_write(0, buf, n);
        }
        tud_cdc_n_write_flush(0);
        xSemaphoreGive(s_tx_mtx);
    }
}
#else
void pump() {}
#endif

void task(void*) {
#if !HTB_DIAG
    int reboot_allowed = -1;
#endif
    for (;;) {
        s_heartbeat.store(s_heartbeat.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
#if !HTB_DIAG
        // Arduino's CDC reboots into the bootloader on a 1200-baud "touch" (how
        // firmware is uploaded). That bypasses our own reboot checks, so allow it
        // only while disarmed and not in receiver flashing mode.
        {
            const int allow = (!s_pt.load() && !s_host.passthroughBlockedByArm()) ? 1 : 0;
            if (allow != reboot_allowed) {
                reboot_allowed = allow;
                Serial.enableReboot(allow != 0);
            }
        }
#endif
        if (s_exit_req.load()) {
            delay(20);
            supervisor::restart(Reason::PtExit);  // clean state after passthrough
        }
        if (s_pt.load()) {
            pump();
            vTaskDelay(1);
            continue;
        }
        int n = 0;
        while (Serial.available() > 0 && n++ < 256) {
            s_cli.feed((uint8_t)Serial.read());
            if (s_cli.passthroughStarted()) break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

}  // namespace

void begin() {
    s_tx_mtx = xSemaphoreCreateMutex();
    Serial.setRxBufferSize(4096);
    Serial.setTxTimeoutMs(20);
#if !HTB_DIAG
    Serial.onEvent(ARDUINO_USB_CDC_LINE_CODING_EVENT, onCdcEvent);
    USB.onEvent(ARDUINO_USB_STOPPED_EVENT, onUsbEvent);
    // Arduino creates the TinyUSB device task unpinned at configMAX_PRIORITIES-1,
    // the bridge's own priority. An equal-priority unpinned task may be
    // time-sliced onto core 1 and pause the RC loop whenever USB is busy. One
    // level lower, it can never run on core 1 while the bridge does.
    if (TaskHandle_t h = xTaskGetHandle("usbd")) vTaskPrioritySet(h, configMAX_PRIORITIES - 2);
#endif
    xTaskCreatePinnedToCore(task, "usb", 6144, nullptr, 10, nullptr, 0);
}

void log(const char* fmt, ...) {
    if (!s_log.load() || s_pt.load()) return;
    char b[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b) - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(b) - 3) n = sizeof(b) - 3;
    b[n++] = '\r';
    b[n++] = '\n';
    writeAll(b, (size_t)n);
}

bool logEnabled() { return s_log.load(); }
bool passthroughActive() { return s_pt.load(); }
void requestPassthroughExit() { s_exit_req.store(true); }
uint32_t heartbeat() { return s_heartbeat.load(std::memory_order_relaxed); }

}  // namespace usb
}  // namespace htb
