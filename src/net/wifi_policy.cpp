#include "net/wifi_policy.h"

namespace htb {

static inline bool timeReached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

bool WifiPolicy::update(const Inputs& in) {
    const uint32_t now = in.now_ms;

    // --- BOOT button long press -> forced AP window ---
    if (in.button_down) {
        if (!button_was_down_) {
            button_down_since_ = now;
            button_fired_ = false;
        }
        if (!button_fired_ && (now - button_down_since_) >= kButtonHoldMs) {
            button_fired_ = true;
            forced_ = true;
            force_until_ = now + kForceDurationMs;
        }
    }
    button_was_down_ = in.button_down;
    if (forced_ && timeReached(now, force_until_)) forced_ = false;

    // --- Arm state ---
    if (in.link_up && in.armed) {
        armed_latch_ = true;
        disarmed_valid_ = false;
    } else if (in.link_up) {
        // A positive disarmed observation clears the latch.
        armed_latch_ = false;
        if (!disarmed_valid_) {
            disarmed_valid_ = true;
            disarmed_since_ = now;
        }
    } else {
        // Link down. If we were armed, stay off until disarmed is seen.
        if (!armed_latch_ && !disarmed_valid_) {
            disarmed_valid_ = true;
            disarmed_since_ = now;
        }
    }

    bool on = !armed_latch_ && disarmed_valid_ && (now - disarmed_since_) >= in.on_delay_ms;
    want_on_ = forced_ || on;
    return want_on_;
}

uint32_t WifiPolicy::forcedRemainingMs(uint32_t now_ms) const {
    if (!forced_) return 0;
    return (int32_t)(force_until_ - now_ms) > 0 ? force_until_ - now_ms : 0;
}

}  // namespace htb
