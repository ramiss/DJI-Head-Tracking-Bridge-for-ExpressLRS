// Fault / restart reasons, the boot record that survives software resets, and
// the small watchdog helpers used by the supervisor. Pure C++ (host-testable).
//
// Safety model:
//  * Any fault makes HT-Bridge stop transmitting to the FC (the FC sees the
//    same thing as an ELRS receiver that has stopped sending, and enters its
//    own RX failsafe), then the chip restarts.
//  * After kSafeModeAfter consecutive fault restarts the bridge boots in safe
//    mode: head tracking is forced off, so it is a plain transparent pipe.
#pragma once

#include <stdint.h>

namespace htb {

enum class Reason : uint8_t {
    None = 0,

    // Faults detected by core 1 (it silences the FC output itself).
    FcTxOverflow = 1,   // bytes to the FC had to be dropped
    PipeInvariant = 2,  // bytes in != bytes out (+ held) on the RX->FC pipe
    FcTxStall = 3,      // FC UART TX stopped draining
    HtInvalid = 4,      // head-tracking output not finite / outside limits
    ConfigGuard = 5,    // adopted config breaks a target-channel guard
    SelfTest = 6,       // injected on purpose by the 'selftest fault' CLI command

    // Faults detected by the core-0 supervisor.
    Core1Stall = 16,  // bridge loop stopped running
    PtUsbStall = 17,  // USB pump stopped while in receiver passthrough

    // Hardware resets reported by the chip that count as faults.
    Panic = 24,
    Watchdog = 25,

    // Not faults.
    PowerOn = 32,
    UserReboot = 33,
    FactoryReset = 34,
    OtaDone = 35,
    PtExit = 36,
    PtIdleTimeout = 37,
    Brownout = 38,
    Unknown = 39,
};

const char* reasonName(Reason r);
inline bool isFault(Reason r) { return (uint8_t)r != 0 && (uint8_t)r < 32; }

// What the chip says caused the last reset (mapped from esp_reset_reason()).
enum class HwReset : uint8_t { PowerOn, Software, Panic, Watchdog, Brownout, Other };

// Lives in RTC no-init RAM: survives software, panic and watchdog resets,
// garbage after power-on (detected with magic + check word).
struct BootRecord {
    uint32_t magic;
    uint8_t pending;      // Reason recorded just before a restart we initiated
    uint8_t last;         // Reason for the current boot
    uint8_t consecutive;  // consecutive fault restarts
    uint8_t flags;        // kBootFlag*
    uint32_t boots;
    uint32_t check;
};

constexpr uint32_t kBootRecordMagic = 0x48544231u;  // "HTB1"
constexpr uint8_t kSafeModeAfter = 3;
constexpr uint32_t kHealthyUptimeMs = 60000;  // clears the consecutive count
// Set by a crash or watchdog reset; cleared by power-on or a deliberate restart.
// While set, Wi-Fi only comes on with the BOOT button (a crash is most likely in
// the Wi-Fi/web code, and this stops it from restarting the chip over and over).
constexpr uint8_t kBootFlagCrashed = 0x01;

struct BootInfo {
    Reason last;
    uint8_t consecutive;
    bool safe_mode;
    bool wifi_locked;  // crash/watchdog reset since the last power-on or deliberate restart
};

// Call once at boot. Validates/initialises the record and decides safe mode.
BootInfo bootRecordUpdate(BootRecord& r, HwReset hw);
// Call just before a restart we initiate.
void bootRecordSetPending(BootRecord& r, Reason why);
// Call once the device has run healthy for kHealthyUptimeMs (not in safe mode).
void bootRecordClearConsecutive(BootRecord& r);
bool bootRecordValid(const BootRecord& r);

// Heartbeat stall meter. Each update contributes at most max_tick_ms, so a
// frozen observer (e.g. both cores parked for a flash write) is not mistaken
// for a stall of the observed task.
class StallMeter {
   public:
    explicit StallMeter(uint32_t max_tick_ms = 10) : max_tick_(max_tick_ms) {}
    void reset(uint32_t hb) {
        last_ = hb;
        stall_ = 0;
    }
    uint32_t update(uint32_t hb, uint32_t elapsed_ms) {
        if (elapsed_ms > max_tick_) elapsed_ms = max_tick_;
        if (hb == last_) {
            stall_ += elapsed_ms;
        } else {
            last_ = hb;
            stall_ = 0;
        }
        return stall_;
    }
    uint32_t stallMs() const { return stall_; }

   private:
    uint32_t max_tick_;
    uint32_t last_ = 0;
    uint32_t stall_ = 0;
};

// Receiver-passthrough watchdog (the FC is already silent while it runs).
//  * USB pump task stops running for kPtUsbStallMs       -> PtUsbStall (fault)
//  * no host->receiver bytes for kPtIdleTimeoutMs        -> PtIdleTimeout
constexpr uint32_t kPtUsbStallMs = 1000;
constexpr uint32_t kPtIdleTimeoutMs = 10u * 60u * 1000u;

class PtWatchdog {
   public:
    void start(uint32_t usb_hb) {
        usb_.reset(usb_hb);
        active_ = true;
    }
    void stop() { active_ = false; }
    bool active() const { return active_; }
    // elapsed_ms: time since the previous update. idle_ms: time since the
    // host last sent a byte to the receiver (or since passthrough started).
    Reason update(uint32_t elapsed_ms, uint32_t usb_hb, uint32_t idle_ms) {
        if (!active_) return Reason::None;
        if (usb_.update(usb_hb, elapsed_ms) > kPtUsbStallMs) return Reason::PtUsbStall;
        if (idle_ms > kPtIdleTimeoutMs) return Reason::PtIdleTimeout;
        return Reason::None;
    }

   private:
    StallMeter usb_;
    bool active_ = false;
};

}  // namespace htb
