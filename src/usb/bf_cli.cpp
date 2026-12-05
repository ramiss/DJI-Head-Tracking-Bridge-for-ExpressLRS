#include "usb/bf_cli.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace htb {

void UsbCli::print(const char* s) { host_.write(s, strlen(s)); }

void UsbCli::printf(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) host_.write(buf, (size_t)(n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1));
}

// Betaflight cli.c: cliEnter() prints this line, then cliPrompt() "\r\n# ".
void UsbCli::enterBf() {
    bf_mode_ = true;
    len_ = 0;
    print("\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n");
    bfPrompt();
}

void UsbCli::bfPrompt() { print("\r\n# "); }

void UsbCli::feed(uint8_t c) {
    if (passthrough_) return;  // USB now belongs to the passthrough pump

    // CRLF handling: CR ends the line; a directly following LF is swallowed.
    if (c == '\n' && last_was_cr_) {
        last_was_cr_ = false;
        return;
    }
    last_was_cr_ = (c == '\r');

    if (c == '\r' || c == '\n') {
        line_[len_] = '\0';
        bool had_input = len_ > 0;
        len_ = 0;
        if (bf_mode_) {
            if (!had_input) return;  // Betaflight: empty line, no new prompt
            print("\r\n");
            execBf(line_);
        } else {
            if (!had_input) return;
            print("\r\n");
            execNormal(line_);
        }
        return;
    }

    // '#' as the first character of a line: enter (or re-enter) BF CLI.
    // Sent by the ELRS tools without CR/LF.
    if (c == '#' && len_ == 0) {
        enterBf();
        return;
    }

    if (c == 127 || c == 8) {  // backspace
        if (len_ > 0) {
            len_--;
            print("\010 \010");
        }
        return;
    }
    if (c == 3 && !bf_mode_) {  // Ctrl-C clears the line
        len_ = 0;
        print("^C\r\n");
        return;
    }
    if (c < 32 || c > 126) return;
    if (c == ' ' && len_ == 0) return;  // ignore leading spaces
    if (len_ >= kLineMax) return;
    line_[len_++] = (char)c;
    char echo[2] = {(char)c, 0};
    print(echo);
}

// ---------------------------------------------------------------------------
static char* trim(char* s) {
    while (*s == ' ' || *s == '\t') s++;
    char* e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t')) *--e = '\0';
    return s;
}

static char* nextToken(char** p) {
    char* s = *p;
    while (*s == ' ') s++;
    if (!*s) {
        *p = s;
        return nullptr;
    }
    char* t = s;
    while (*s && *s != ' ') s++;
    if (*s) *s++ = '\0';
    *p = s;
    return t;
}

void UsbCli::execNormal(char* line) {
    char* p = trim(line);
    char* cmd = nextToken(&p);
    if (!cmd) return;
    if (!strcmp(cmd, "help")) {
        print("HT-Bridge CLI commands:\r\n"
              "  help            this text\r\n"
              "  status          live status summary\r\n"
              "  config          dump configuration JSON\r\n"
              "  log on|off      enable/disable debug log output on USB\r\n"
              "  reboot          restart the device\r\n"
              "  selftest fault  bench test: simulate a bridge fault (FC output silenced, restart)\r\n"
              "  selftest stall  bench test: freeze the bridge loop (supervisor restart)\r\n"
              "  selftest wdt    bench test: stop feeding the hardware watchdog (chip reset ~0.5 s)\r\n"
              "  selftest panic  bench test: crash core 0 (panic reset; Wi-Fi then needs BOOT)\r\n"
              "  #               enter Betaflight CLI emulation (receiver passthrough)\r\n");
    } else if (!strcmp(cmd, "status")) {
        host_.printStatus();
    } else if (!strcmp(cmd, "config")) {
        host_.printConfig();
    } else if (!strcmp(cmd, "log")) {
        char* a = nextToken(&p);
        if (a && !strcmp(a, "on"))
            host_.setLog(true);
        else if (a && !strcmp(a, "off"))
            host_.setLog(false);
        printf("log %s\r\n", host_.logEnabled() ? "on" : "off");
    } else if (!strcmp(cmd, "reboot")) {
        host_.reboot();  // host prints the result (refused while armed)
    } else if (!strcmp(cmd, "selftest")) {
        char* a = nextToken(&p);
        if (a && (!strcmp(a, "fault") || !strcmp(a, "stall") || !strcmp(a, "wdt") || !strcmp(a, "panic")))
            host_.selfTest(a);  // host prints the result (refused while armed)
        else
            print("usage: selftest fault|stall|wdt|panic\r\n");
    } else if (!strcmp(cmd, "version")) {
        printf("HT-Bridge %s\r\n", host_.firmwareVersion());
    } else {
        printf("Unknown command '%s'. Type 'help'.\r\n", cmd);
    }
}

// ---------------------------------------------------------------------------
struct BfSetting {
    const char* name;
    const char* value;
};

// Read-only settings the ELRS tools query (BFinitPassthrough.py _validate_serialrx).
static const BfSetting kBfSettings[] = {
    {"serialrx_provider", "CRSF"},
    {"serialrx_inverted", "OFF"},
    {"serialrx_halfduplex", "OFF"},
};

void UsbCli::bfGet(const char* name) {
    if (!name || !*name) {
        for (const auto& s : kBfSettings) printf("%s = %s\r\n", s.name, s.value);
        return;
    }
    bool any = false;
    for (const auto& s : kBfSettings) {
        if (strstr(s.name, name)) {  // Betaflight 'get' matches substrings
            printf("%s = %s\r\n", s.name, s.value);
            any = true;
        }
    }
    if (!any) printf("###ERROR IN get: INVALID NAME: %s###\r\n", name);
}

void UsbCli::bfSerialPassthrough(char* args) {
    char* port = nextToken(&args);
    char* baud_s = nextToken(&args);
    if (!port) {
        print("###ERROR IN serialpassthrough: INVALID ARGUMENT COUNT###\r\n");
        bfPrompt();
        return;
    }
    if (strcmp(port, kBfPort) != 0 && strcmp(port, "UART2") != 0) {
        printf("###ERROR IN serialpassthrough: INVALID PORT: %s###\r\n", port);
        bfPrompt();
        return;
    }
    uint32_t baud = 57600;  // Betaflight default when omitted
    if (baud_s) {
        char* end = nullptr;
        unsigned long b = strtoul(baud_s, &end, 10);
        if (!end || *end || b < 1200 || b > 5000000) {
            printf("###ERROR IN serialpassthrough: INVALID BAUD: %s###\r\n", baud_s);
            bfPrompt();
            return;
        }
        baud = (uint32_t)b;
    }
    if (host_.passthroughBlockedByArm()) {
        print("###ERROR IN serialpassthrough: ARMED, PASSTHROUGH REFUSED###\r\n");
        bfPrompt();
        return;
    }
    char err[96] = {0};
    if (!host_.startPassthrough(baud, err, sizeof(err))) {
        printf("###ERROR IN serialpassthrough: %s###\r\n", err[0] ? err : "FAILED");
        bfPrompt();
        return;
    }
    // Betaflight cliSerialPassthrough output.
    printf("Port%s opened, baud = %lu.\r\n", kBfPort, (unsigned long)baud);
    print("Forwarding, power cycle to exit.\r\n");
    passthrough_ = true;
    bf_mode_ = false;
}

void UsbCli::execBf(char* line) {
    // Betaflight strips everything after '#' (comment) and trailing spaces.
    char* hash = strchr(line, '#');
    if (hash) *hash = '\0';
    char* p = trim(line);
    char* cmd = nextToken(&p);
    if (!cmd) {
        bfPrompt();
        return;
    }
    for (char* c = cmd; *c; c++) *c = (char)tolower((unsigned char)*c);

    if (!strcmp(cmd, "get")) {
        bfGet(trim(p));
    } else if (!strcmp(cmd, "serial")) {
        // Legacy 'serial' listing: identifier, function mask, msp/gps/telem/blackbox baud.
        print("serial 20 1 115200 57600 0 115200\r\n");
        printf("serial %s 64 115200 57600 0 115200\r\n", kBfPort);
    } else if (!strcmp(cmd, "serialpassthrough")) {
        bfSerialPassthrough(p);
        return;  // prints its own prompt on error; no prompt on success
    } else if (!strcmp(cmd, "exit")) {
        print("\r\nLeaving CLI mode, unsaved changes lost.\r\n");
        bf_mode_ = false;
        return;
    } else if (!strcmp(cmd, "save")) {
        print("Saving\r\n");  // nothing to save; leave CLI like Betaflight
        bf_mode_ = false;
        return;
    } else if (!strcmp(cmd, "version")) {
        printf("# Betaflight / HTBRIDGE (HTBR) 4.5.0 emulated by HT-Bridge %s\r\n", host_.firmwareVersion());
    } else if (!strcmp(cmd, "status")) {
        printf("HT-Bridge %s Betaflight CLI emulation\r\n", host_.firmwareVersion());
        printf("Arming: %s\r\n", host_.passthroughBlockedByArm() ? "ARMED" : "DISARMED");
    } else if (!strcmp(cmd, "help")) {
        print("Emulated commands: exit, get, help, save, serial, serialpassthrough, status, version\r\n");
    } else if (!strcmp(cmd, "set")) {
        print("###ERROR IN set: SETTINGS ARE READ-ONLY IN EMULATION###\r\n");
    } else {
        print("###ERROR IN input: UNKNOWN COMMAND, TRY 'HELP'###\r\n");
    }
    bfPrompt();
}

}  // namespace htb
