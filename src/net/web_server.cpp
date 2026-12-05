#include "net/web_server.h"

#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>

#include "bridge/bridge_core.h"
#include "config/config_manager.h"
#include "diag/status_json.h"
#include "diag/supervisor.h"
#include "net/wifi_mgr.h"
#include "usb/usb_mgr.h"
#include "version.h"
#include "web_index_gz.h"

namespace htb {
namespace web {

namespace {

AsyncWebServer s_server(80);
AsyncWebSocket s_ws("/ws");

volatile uint32_t s_reboot_at = 0;
volatile bool s_reboot_pending = false;
volatile Reason s_reboot_reason = Reason::UserReboot;
// The TCP/IP stack only exists once Wi-Fi has been started; AsyncServer::begin()
// before that asserts (null lwIP core lock) and crash-loops the chip.
bool s_listening = false;

constexpr size_t kMaxBody = 16 * 1024;
// A failed allocation aborts (restart = RC blackout). The status JSON needs a
// few contiguous kB per build and per queued WS message: below this much
// contiguous heap, skip optional work rather than risk it.
constexpr size_t kMinFreeBlock = 24 * 1024;

bool heapLow() { return ESP.getMaxAllocHeap() < kMinFreeBlock; }
constexpr uint32_t kWsPeriodMs = 50;  // 20 Hz
char s_status_buf[8192];  // generous: if the status JSON ever stopped fitting, the Live tab would go blank

// OTA state
bool s_ota_ok = false;
bool s_ota_active = false;
char s_ota_err[96] = {0};

bool armedNow() {
    bridge::ArmView v = bridge::armView();
    return v.armed || supervisor::armedLatched();
}

void sendJson(AsyncWebServerRequest* req, int code, JsonDocument& d) {
    String s;
    serializeJson(d, s);
    req->send(code, "application/json", s);
}

void sendErr(AsyncWebServerRequest* req, int code, const char* msg) {
    JsonDocument d;
    d["ok"] = false;
    d["error"] = msg;
    sendJson(req, code, d);
}

void sendOk(AsyncWebServerRequest* req) {
    JsonDocument d;
    d["ok"] = true;
    sendJson(req, 200, d);
}

// Collects the request body into req->_tempObject (freed by the library).
void collectBody(AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
    if (total > kMaxBody) return;
    if (index == 0) {
        req->_tempObject = malloc(total + 1);
        if (!req->_tempObject) return;
    }
    char* b = (char*)req->_tempObject;
    if (!b || index + len > total) return;
    memcpy(b + index, data, len);
    if (index + len == total) b[total] = '\0';
}

const char* bodyOf(AsyncWebServerRequest* req, size_t& len) {
    len = req->contentLength();
    if (len == 0 || len > kMaxBody || !req->_tempObject) return nullptr;
    return (const char*)req->_tempObject;
}

void configResponse(JsonDocument& d) {
    toJson(cfgmgr::current(), d["config"].to<JsonObject>());
    JsonObject meta = d["meta"].to<JsonObject>();
    meta["schema"] = kConfigSchemaVersion;
    meta["fw"] = HTB_FW_VERSION;
    meta["build"] = __DATE__ " " __TIME__;
    meta["dirty"] = cfgmgr::dirty();
    JsonArray b = meta["bauds"].to<JsonArray>();
    for (size_t i = 0; i < kNumCrsfBauds; i++) b.add(kCrsfBauds[i]);
    JsonArray p = meta["tx_powers"].to<JsonArray>();
    for (size_t i = 0; i < kNumTxPowers; i++) p.add(kTxPowersDbm[i]);
}

void handleGetConfig(AsyncWebServerRequest* req) {
    JsonDocument d;
    d["ok"] = true;
    configResponse(d);
    sendJson(req, 200, d);
}

void handlePostConfig(AsyncWebServerRequest* req) {
    size_t len;
    const char* body = bodyOf(req, len);
    if (!body) return sendErr(req, 400, "missing or too large body");
    JsonDocument in;
    if (deserializeJson(in, body, len)) return sendErr(req, 400, "invalid JSON");
    ValidationResult errs;
    bool ok = cfgmgr::applyJson(in.as<JsonVariantConst>(), errs);
    JsonDocument d;
    cfgmgr::writeErrors(errs, d.to<JsonObject>());
    d["ok"] = ok;
    configResponse(d);
    sendJson(req, ok ? 200 : 422, d);
}

void handleImport(AsyncWebServerRequest* req) {
    size_t len;
    const char* body = bodyOf(req, len);
    if (!body) return sendErr(req, 400, "missing or too large body");
    ValidationResult errs;
    bool ok = cfgmgr::importText(body, len, errs);
    JsonDocument d;
    cfgmgr::writeErrors(errs, d.to<JsonObject>());
    d["ok"] = ok;
    configResponse(d);
    sendJson(req, ok ? 200 : 422, d);
}

void handleExport(AsyncWebServerRequest* req) {
    JsonDocument d;
    toJson(cfgmgr::current(), d.to<JsonObject>());
    String s;
    serializeJsonPretty(d, s);
    AsyncWebServerResponse* r = req->beginResponse(200, "application/json", s);
    r->addHeader("Content-Disposition", "attachment; filename=\"htbridge-config.json\"");
    req->send(r);
}

void handleSave(AsyncWebServerRequest* req) {
    char err[64];
    if (!cfgmgr::save(err, sizeof(err))) return sendErr(req, armedNow() ? 409 : 500, err);
    sendOk(req);
}

void handleFactoryReset(AsyncWebServerRequest* req) {
    char err[64];
    if (!cfgmgr::factoryReset(err, sizeof(err))) return sendErr(req, armedNow() ? 409 : 500, err);
    sendOk(req);
    scheduleReboot(500, Reason::FactoryReset);
}

void handleOtaUpload(AsyncWebServerRequest* req, const String&, size_t index, uint8_t* data, size_t len,
                     bool final) {
    if (index == 0) {
        s_ota_ok = false;
        s_ota_err[0] = '\0';
        if (armedNow()) {
            snprintf(s_ota_err, sizeof(s_ota_err), "refused while armed");
            return;
        }
        if (usb::passthroughActive()) {
            snprintf(s_ota_err, sizeof(s_ota_err), "refused during passthrough");
            return;
        }
        supervisor::flashBegin();
        s_ota_active = true;
        // Connection lost mid-upload: no final chunk and no done handler. Release
        // the flash guard here, or the watchdogs stay on their long timeouts.
        req->onDisconnect([]() {
            if (!s_ota_active) return;
            Update.abort();
            s_ota_active = false;
            supervisor::flashEnd();
        });
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
            snprintf(s_ota_err, sizeof(s_ota_err), "begin failed: %s", Update.errorString());
            s_ota_active = false;
            supervisor::flashEnd();
            return;
        }
    }
    if (!s_ota_active) return;
    if (armedNow()) {  // armed mid-upload: abort, never keep writing flash
        Update.abort();
        snprintf(s_ota_err, sizeof(s_ota_err), "aborted: armed during upload");
        s_ota_active = false;
        supervisor::flashEnd();
        return;
    }
    if (len && Update.write(data, len) != len) {
        snprintf(s_ota_err, sizeof(s_ota_err), "write failed: %s", Update.errorString());
        Update.abort();
        s_ota_active = false;
        supervisor::flashEnd();
        return;
    }
    if (final) {
        if (Update.end(true)) {
            s_ota_ok = true;
        } else {
            snprintf(s_ota_err, sizeof(s_ota_err), "end failed: %s", Update.errorString());
        }
        s_ota_active = false;
        supervisor::flashEnd();
    }
}

void handleOtaDone(AsyncWebServerRequest* req) {
    if (s_ota_ok) {
        sendOk(req);
        scheduleReboot(800, Reason::OtaDone);
        return;
    }
    if (s_ota_active) {  // connection ended early
        Update.abort();
        s_ota_active = false;
        supervisor::flashEnd();
    }
    sendErr(req, armedNow() ? 409 : 400, s_ota_err[0] ? s_ota_err : "upload incomplete");
}

void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient*, AwsEventType, void*, uint8_t*, size_t) {
    // Push-only socket; commands use the REST API.
}

bool isCaptiveRequest(AsyncWebServerRequest* req) {
    String host = req->host();
    return host.length() && host != "192.168.4.1" && host != "192.168.4.1:80";
}

// Our DNS answers every name with 192.168.4.1. So a phone's connectivity
// probe (or any URL typed while connected) reaches us under a foreign host
// name. Registered first, this sends every such request, whatever its path, to
// the real address. The captive-portal popup then shows http://192.168.4.1/,
// never the UI under someone else's name.
class CaptiveRedirect : public AsyncWebHandler {
   public:
    bool canHandle(AsyncWebServerRequest* req) const override { return isCaptiveRequest(req); }
    void handleRequest(AsyncWebServerRequest* req) override { req->redirect("http://192.168.4.1/"); }
    bool isRequestHandlerTrivial() const override { return true; }
};

}  // namespace

void scheduleReboot(uint32_t delay_ms, Reason why) {
    s_reboot_reason = why;
    s_reboot_at = millis() + delay_ms;
    s_reboot_pending = true;
}

void begin() {
    s_server.addHandler(new CaptiveRedirect());  // first: foreign host names never reach the UI routes
    s_ws.onEvent(onWsEvent);
    s_server.addHandler(&s_ws);

    s_server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncWebServerResponse* r = req->beginResponse(200, "text/html", WEB_INDEX_GZ, WEB_INDEX_GZ_LEN);
        r->addHeader("Content-Encoding", "gzip");
        r->addHeader("Cache-Control", "no-store");
        req->send(r);
    });

    s_server.on("/api/config", HTTP_GET, handleGetConfig);
    s_server.on("/api/config", HTTP_POST, handlePostConfig, nullptr, collectBody);
    s_server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* req) {
        // Own buffer: this runs in the AsyncTCP task, the WS push in the system task.
        constexpr size_t kCap = sizeof(s_status_buf);
        if (heapLow()) return req->send(503, "application/json", "{\"ok\":false,\"error\":\"low memory\"}");
        char* buf = (char*)malloc(kCap);
        if (!buf) return sendErr(req, 503, "out of memory");
        size_t n = status::buildJson(buf, kCap);
        if (!n) {
            free(buf);
            return sendErr(req, 503, "status unavailable");
        }
        String body(buf);
        free(buf);
        req->send(200, "application/json", body);
    });
    s_server.on("/api/save", HTTP_POST, handleSave);
    s_server.on("/api/recenter", HTTP_POST, [](AsyncWebServerRequest* req) {
        bridge::requestRecenter();
        sendOk(req);
    });
    s_server.on("/api/recenter/clear", HTTP_POST, [](AsyncWebServerRequest* req) {
        bridge::requestRecenterClear();
        sendOk(req);
    });
    s_server.on("/api/stats/reset", HTTP_POST, [](AsyncWebServerRequest* req) {
        bridge::requestStatsReset();
        sendOk(req);
    });
    s_server.on("/api/export", HTTP_GET, handleExport);
    s_server.on("/api/import", HTTP_POST, handleImport, nullptr, collectBody);
    s_server.on("/api/factory-reset", HTTP_POST, handleFactoryReset);
    s_server.on("/api/reboot", HTTP_POST, [](AsyncWebServerRequest* req) {
        // A reboot means an RC blackout until the bridge is back: never while armed.
        if (armedNow()) return sendErr(req, 409, "refused while armed");
        sendOk(req);
        scheduleReboot(300, Reason::UserReboot);
    });
    s_server.on("/api/passthrough/exit", HTTP_POST, [](AsyncWebServerRequest* req) {
        sendOk(req);
        usb::requestPassthroughExit();
    });
    s_server.on("/api/ota", HTTP_POST, handleOtaDone, handleOtaUpload);

    // Captive portal: anything else (OS connectivity checks etc.) -> UI.
    s_server.onNotFound([](AsyncWebServerRequest* req) {
        if (req->method() == HTTP_GET) {  // unknown page on our own address
            req->redirect("http://192.168.4.1/");
            return;
        }
        sendErr(req, 404, "not found");
    });

    // Listening starts in loop() once the AP is up (see s_listening).
}

void loop() {
    static uint32_t last_push = 0, last_cleanup = 0;
    uint32_t now = millis();
    if (!s_listening) {
        if (!wifi::isOn()) return;  // nothing to serve yet (no reboot can be pending either)
        s_server.begin();
        s_listening = true;
    }
    if (now - last_push >= kWsPeriodMs) {
        last_push = now;
        if (s_ws.count() > 0 && !heapLow()) {
            size_t n = status::buildJson(s_status_buf, sizeof(s_status_buf));
            if (n) s_ws.textAll(s_status_buf, n);
        }
    }
    if (now - last_cleanup >= 1000) {
        last_cleanup = now;
        s_ws.cleanupClients();
    }
    // A deferred reboot never fires while armed (it would blank RC); it waits.
    if (s_reboot_pending && (int32_t)(now - s_reboot_at) >= 0 && !armedNow()) {
        delay(50);
        supervisor::restart(s_reboot_reason);
    }
}

}  // namespace web
}  // namespace htb
