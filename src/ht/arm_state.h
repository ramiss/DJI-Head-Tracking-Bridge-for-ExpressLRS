// Link-up and arm-state tracking (pure C++).
#pragma once

#include <stdint.h>

#include "htb_attr.h"

namespace htb {

constexpr uint32_t kLinkTimeoutMs = 500;   // no valid RC frame -> link down
constexpr uint32_t kFmHintMaxAgeMs = 1000; // flight-mode frame must be this fresh

// How each FC marks "disarmed" in the CRSF flight-mode frame (0x21):
//  * Betaflight appends '*' (ready), '!' (arming disabled) or '?' (GPS rescue
//    unavailable) when disarmed and not in failsafe (telemetry/crsf.c).
//  * INAV sends "OK", "WAIT" or "!ERR" when disarmed, the mode name when armed.
//  * ArduPilot appends '*' when disarmed only if RC_OPTIONS "annotate CRSF
//    flight mode with * on disarm" is set; otherwise nothing tells them apart.
// "!FS!" (failsafe) is treated as armed (conservative). Empty -> not armed.
bool flightModeIsDisarmMarker(const char* s);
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
    // The FC has sent a recognised "disarmed" marker since boot. Until then
    // the hint is ignored: an FC that never marks disarm (ArduPilot without
    // the '*' option) would otherwise look armed all the time.
    bool fmLearned() const { return fm_learned_; }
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
    bool fm_learned_ = false;
    uint32_t last_rc_ms_ = 0;
    uint32_t last_fm_ms_ = 0;
};

}  // namespace htb
