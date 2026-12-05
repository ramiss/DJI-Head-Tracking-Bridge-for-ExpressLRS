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
        if (!armed_latch_) armed_since_ = now;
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

    // --- Idle timeout ---
    if (armed_latch_ || forced_ || in.idle_off_ms == 0) idle_off_ = false;  // arm / BOOT / disabled
    // Keep an AP that is already on (never start one while armed):
    //  * stay_on_armed: through arming and the on-delay after disarming (no blip);
    //  * otherwise for arm_grace_ms after arming if a client is connected, so the
    //    web UI can show "Wi-Fi is disabled while armed".
    bool keep = false;
    if (want_on_) {
        if (in.stay_on_armed)
            keep = true;
        else if (armed_latch_ && in.clients > 0 && (now - armed_since_) < in.arm_grace_ms)
            keep = true;
    }
    bool want = forced_ || ((on || keep) && !idle_off_);
    if (want && !forced_ && !armed_latch_ && in.idle_off_ms) {
        if (!idle_timing_ || !want_on_ || in.clients > 0) {
            idle_since_ = now;  // just came on, or someone is connected
            idle_timing_ = true;
        } else if ((now - idle_since_) >= in.idle_off_ms) {
            idle_off_ = true;
            want = false;
        }
    }
    if (!want || forced_ || armed_latch_ || !in.idle_off_ms) idle_timing_ = false;  // restarts after disarm
    want_on_ = want;
    return want_on_;
}

uint32_t WifiPolicy::idleRemainingMs(uint32_t now_ms, uint32_t idle_off_ms) const {
    if (!idle_timing_ || !idle_off_ms) return 0;
    uint32_t el = now_ms - idle_since_;
    return el >= idle_off_ms ? 0 : idle_off_ms - el;
}

uint32_t WifiPolicy::forcedRemainingMs(uint32_t now_ms) const {
    if (!forced_) return 0;
    return (int32_t)(force_until_ - now_ms) > 0 ? force_until_ - now_ms : 0;
}

}  // namespace htb
