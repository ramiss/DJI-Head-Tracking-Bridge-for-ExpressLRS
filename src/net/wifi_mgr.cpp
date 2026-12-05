#include "net/wifi_mgr.h"

#include <WiFi.h>

#include "esp_mac.h"

#include "board_pins.h"
#include "bridge/bridge_core.h"
#include "config/config_manager.h"
#include "diag/supervisor.h"
#include "net/wifi_policy.h"
#include "usb/usb_mgr.h"

namespace htb {
namespace wifi {

namespace {
WifiPolicy s_policy;
// After arming, the AP stays up this long if a client is connected, so the web
// UI receives the armed state (20 Hz) and shows "Wi-Fi is disabled while armed".
constexpr uint32_t kArmGraceMs = 1000;
bool s_on = false;
char s_ssid[33];
const IPAddress kApIp(192, 168, 4, 1);
const IPAddress kMask(255, 255, 255, 0);

void makeSsid(const Config& c) {
    if (c.wifi.ssid[0]) {
        snprintf(s_ssid, sizeof(s_ssid), "%s", c.wifi.ssid);
        return;
    }
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ssid, sizeof(s_ssid), "HTBridge-%02X%02X", mac[4], mac[5]);
}

void turnOn() {
    // AP settings are read at each start; changes apply on the next Wi-Fi start.
    Config c = cfgmgr::current();
    makeSsid(c);
    // Starting Wi-Fi may write PHY calibration data to NVS (flash): only ever
    // done while disarmed (policy), see BENCH_TEST.md.
    supervisor::FlashGuard g;
    bool ok_mode = WiFi.mode(WIFI_AP);
    bool ok_cfg = WiFi.softAPConfig(kApIp, kApIp, kMask);
    const char* pw = c.wifi.password[0] ? c.wifi.password : nullptr;
    bool ok_ap = WiFi.softAP(s_ssid, pw, c.wifi.channel, 0, 4);
    bool ok_pwr = WiFi.setTxPower((wifi_power_t)(int)(c.wifi.tx_power_dbm * 4.0f + 0.5f));
    usb::log("wifi: mode=%d cfg=%d softAP=%d txpower=%d -> ch %d, %.1f dBm, ip %s, mac %s", ok_mode, ok_cfg, ok_ap,
             ok_pwr, (int)WiFi.channel(), WiFi.getTxPower() / 4.0f, WiFi.softAPIP().toString().c_str(),
             WiFi.softAPmacAddress().c_str());
    s_on = true;
    usb::log("wifi: AP on (%s)", s_ssid);
}

void turnOff() {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    s_on = false;
    usb::log("wifi: off");
}
}  // namespace

void begin(const Config& c) {
    pinMode(PIN_BOOT_BUTTON, INPUT_PULLUP);
    WiFi.persistent(false);  // never write Wi-Fi config to NVS
    WiFi.mode(WIFI_OFF);
    makeSsid(c);
}

void loop() {
    LiveSnapshot s;
    bool link = false, armed = false;
    if (bridge::readSnapshot(s)) {
        link = s.link_up;
        armed = s.armed;
    }
    Config c = cfgmgr::current();
    static uint32_t clients = 0, last_count_ms = 0;
    const uint32_t now = millis();
    if (!s_on) {
        clients = 0;
    } else if (now - last_count_ms >= 250) {
        last_count_ms = now;
        clients = (uint32_t)WiFi.softAPgetStationNum();
    }
    WifiPolicy::Inputs in{now, link, armed, digitalRead(PIN_BOOT_BUTTON) == LOW, c.wifi.on_delay_ms};
    in.clients = clients;
    in.idle_off_ms = c.wifi.idle_off ? (uint32_t)c.wifi.idle_off_s * 1000u : 0;
    in.arm_grace_ms = kArmGraceMs;
    in.stay_on_armed = c.wifi.stay_on_armed;
    bool want = s_policy.update(in);
    supervisor::setArmedLatched(s_policy.armedLatched());
    // After a crash or watchdog reset, the Wi-Fi/web code is the likeliest
    // culprit: keep it off (no restart loop) unless forced with the BOOT button.
    // Cleared by a power cycle or a deliberate restart.
    if (want && supervisor::bootInfo().wifi_locked && s_policy.forcedRemainingMs(in.now_ms) == 0) {
        static bool told = false;
        if (!told) {
            told = true;
            usb::log("wifi: held off after a crash/watchdog reset; hold BOOT 3 s to turn it on");
        }
        want = false;
    }
    // Never start Wi-Fi while armed (it may write PHY calibration to flash),
    // except when forced with the BOOT button (recovery).
    if (want && !s_on && (!s_policy.armedLatched() || s_policy.forced())) turnOn();
    if (!want && s_on) {
        if (s_policy.idleOff()) usb::log("wifi: no client for %u s, turning off (arm+disarm, BOOT or restart brings it back)", c.wifi.idle_off_s);
        turnOff();
    }
}

bool isOn() { return s_on; }
uint32_t forcedRemainingMs() { return s_policy.forcedRemainingMs(millis()); }
uint32_t idleOffRemainingMs() {
    Config c = cfgmgr::current();
    return s_policy.idleRemainingMs(millis(), c.wifi.idle_off ? (uint32_t)c.wifi.idle_off_s * 1000u : 0);
}
int clientCount() { return s_on ? WiFi.softAPgetStationNum() : 0; }
const char* ssid() { return s_ssid; }

}  // namespace wifi
}  // namespace htb
