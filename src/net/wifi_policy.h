// Wi-Fi on/off policy (pure C++).
//
//  * Off immediately when armed.
//  * Back on after `on_delay_ms` of continuously seen disarmed state.
//  * Link lost while armed: stays off until a disarmed state is seen.
//  * Link never came up since boot (bench): on (after the same delay, so a
//    mid-flight reboot does not light up the AP before the first RC frame).
//  * BOOT button held 3 s forces the AP on for 5 minutes regardless.
#pragma once

#include <stdint.h>

namespace htb {

class WifiPolicy {
   public:
    static constexpr uint32_t kButtonHoldMs = 3000;
    static constexpr uint32_t kForceDurationMs = 5u * 60u * 1000u;

    struct Inputs {
        uint32_t now_ms;
        bool link_up;
        bool armed;        // only meaningful while link_up
        bool button_down;  // BOOT button currently pressed
        uint32_t on_delay_ms;
    };

    // Returns true if Wi-Fi should be on.
    bool update(const Inputs& in);

    bool armedLatched() const { return armed_latch_; }
    bool forced() const { return forced_; }
    uint32_t forcedRemainingMs(uint32_t now_ms) const;
    bool wantOn() const { return want_on_; }

   private:
    bool armed_latch_ = false;
    bool disarmed_valid_ = false;
    uint32_t disarmed_since_ = 0;

    bool button_was_down_ = false;
    bool button_fired_ = false;
    uint32_t button_down_since_ = 0;

    bool forced_ = false;
    uint32_t force_until_ = 0;
    bool want_on_ = false;
};

}  // namespace htb
