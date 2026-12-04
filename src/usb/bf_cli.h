// USB text CLI: own commands + Betaflight CLI emulation (pure C++).
//
// Normal mode: small "htb>" CLI. No unsolicited output.
// '#' at the start of a line enters Betaflight CLI emulation, which answers
// exactly what the ExpressLRS tools (src/python/BFinitPassthrough.py and the
// web-flasher's passthrough.js) send and parse:
//   '#'                       -> banner ending in "\r\n# "
//   get serialrx_provider     -> "serialrx_provider = CRSF"
//   get serialrx_inverted     -> "serialrx_inverted = OFF"
//   get serialrx_halfduplex   -> "serialrx_halfduplex = OFF"
//   serial                    -> "serial 1 64 115200 57600 0 115200" (bit 64 = serial RX)
//   serialpassthrough 1 <baud>-> starts passthrough (refused when armed)
// See docs/PASSTHROUGH.md.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace htb {

class CliHost {
   public:
    virtual ~CliHost() = default;
    virtual void write(const char* s, size_t n) = 0;
    // Armed now, or armed when the link was lost and no disarm seen since.
    virtual bool passthroughBlockedByArm() = 0;
    // Switch to passthrough at `baud`. Return false and fill err to refuse.
    virtual bool startPassthrough(uint32_t baud, char* err, size_t err_len) = 0;
    virtual void printStatus() = 0;
    virtual void printConfig() = 0;
    virtual void setLog(bool on) = 0;
    virtual bool logEnabled() = 0;
    virtual void reboot() = 0;
    // Bench fault injection ("fault" or "stall"). Must refuse while armed.
    virtual void selfTest(const char* what) { (void)what; }
    virtual const char* firmwareVersion() = 0;
};

class UsbCli {
   public:
    static constexpr const char* kBfPort = "1";  // reported serial-RX port id
    static constexpr int kLineMax = 160;

    explicit UsbCli(CliHost& host) : host_(host) {}

    void feed(uint8_t c);
    void feed(const char* s) {
        while (*s) feed((uint8_t)*s++);
    }

    bool bfMode() const { return bf_mode_; }
    bool passthroughStarted() const { return passthrough_; }

   private:
    void print(const char* s);
    void printf(const char* fmt, ...);
    void enterBf();
    void bfPrompt();
    void execNormal(char* line);
    void execBf(char* line);
    void bfGet(const char* name);
    void bfSerialPassthrough(char* args);

    CliHost& host_;
    char line_[kLineMax + 1];
    int len_ = 0;
    bool bf_mode_ = false;
    bool passthrough_ = false;
    bool last_was_cr_ = false;
};

}  // namespace htb
