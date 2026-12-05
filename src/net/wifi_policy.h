// Wi-Fi on/off policy (pure C++).
//
//  * Off when armed: immediately if no client is connected, otherwise after
//    arm_grace_ms (so the web UI can show "Wi-Fi is disabled while armed").
//  * Optional stay_on_armed: an AP that is already on when arming stays on.
//    Wi-Fi is never *started* while armed (starting can write flash).
//  * Back on after `on_delay_ms` of continuously seen disarmed state.
//  * Link lost while armed: stays off until a disarmed state is seen.
//  * Link never came up since boot (bench): on (after the same delay, so a
//    mid-flight reboot does not light up the AP before the first RC frame).
//  * BOOT button held 3 s forces the AP on for 5 minutes regardless.
//  * Optional idle timeout (idle_off_ms > 0): no client connected for that long
//    -> off. Back on after arming and disarming again, the BOOT button, or a
//    restart (the policy starts fresh).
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
        uint32_t clients = 0;      // stations connected to the AP
        uint32_t idle_off_ms = 0;  // 0 = no idle timeout
        uint32_t arm_grace_ms = 0; // AP stays up this long after arming if a client is connected
        bool stay_on_armed = false;
    };

    // Returns true if Wi-Fi should be on.
    bool update(const Inputs& in);

    bool armedLatched() const { return armed_latch_; }
    bool forced() const { return forced_; }
    uint32_t forcedRemainingMs(uint32_t now_ms) const;
    bool wantOn() const { return want_on_; }
    bool idleOff() const { return idle_off_; }
    // Time left before the idle timeout turns Wi-Fi off (0 = not counting).
    uint32_t idleRemainingMs(uint32_t now_ms, uint32_t idle_off_ms) const;

   private:
    bool armed_latch_ = false;
    uint32_t armed_since_ = 0;
    bool disarmed_valid_ = false;
    uint32_t disarmed_since_ = 0;

    bool button_was_down_ = false;
    bool button_fired_ = false;
    uint32_t button_down_since_ = 0;

    bool forced_ = false;
    uint32_t force_until_ = 0;
    bool want_on_ = false;

    bool idle_off_ = false;     // timed out; cleared by arming or the BOOT button
    bool idle_timing_ = false;
    uint32_t idle_since_ = 0;   // Wi-Fi on with no client since
};

}  // namespace htb
