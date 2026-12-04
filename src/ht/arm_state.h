// Link-up and arm-state tracking (pure C++).
#pragma once

#include <stdint.h>

#include "htb_attr.h"

namespace htb {

constexpr uint32_t kLinkTimeoutMs = 500;   // no valid RC frame -> link down
constexpr uint32_t kFmHintMaxAgeMs = 1000; // flight-mode frame must be this fresh

// Betaflight appends '*' (ready), '!' (arming disabled) or '?' (GPS rescue
// unavailable) to the flight mode string when disarmed and not in failsafe
// (telemetry/crsf.c). "!FS!" is failsafe and carries no suffix, so it is
// treated as armed (conservative). Empty -> not armed (unknown).
bool flightModeIndicatesArmed(const char* s);

class ArmTracker {
   public:
    void onRcFrame(bool armed_switch, uint32_t now_ms);
    void onFlightMode(const char* s, uint32_t now_ms);
    void update(uint32_t now_ms, bool use_fm_hint);

    bool linkUp() const { return link_up_; }
    bool everLinked() const { return ever_linked_; }
    bool armed() const { return armed_; }
    bool armedSwitch() const { return armed_switch_; }
    bool fmArmedHint() const { return fm_armed_; }
    bool fmFresh() const { return fm_fresh_; }
    uint32_t lastRcMs() const { return last_rc_ms_; }
    uint32_t lastFmMs() const { return last_fm_ms_; }

   private:
    bool ever_linked_ = false;
    bool link_up_ = false;
    bool armed_switch_ = false;
    bool armed_ = false;
    bool fm_seen_ = false;
    bool fm_armed_ = false;
    bool fm_fresh_ = false;
    uint32_t last_rc_ms_ = 0;
    uint32_t last_fm_ms_ = 0;
};

}  // namespace htb
