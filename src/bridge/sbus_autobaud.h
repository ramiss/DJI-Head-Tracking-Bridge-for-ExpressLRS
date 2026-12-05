// SBUS speed auto-detection (100000 / 200000 baud). Pure C++, host-testable.
//
// The configured speed is only where detection starts. If SBUS bytes (or UART
// framing/parity errors) keep arriving for kWindowMs without a valid frame, the
// other speed is tried. A speed is accepted ("locked") after kConfirmFrames
// valid frames in a row, each within kConsecutiveMs of the previous one. Until
// then, frames are not handed to head tracking: random bytes at the wrong speed
// can occasionally look like one valid frame, but never like three in a row.
// No activity at all (O4 off or unplugged) never causes a switch.
#pragma once

#include <stdint.h>

#include "htb_attr.h"

namespace htb {

class SbusAutoBaud {
   public:
    static constexpr uint32_t kWindowMs = 300;
    static constexpr uint32_t kMinActivity = 64;  // bytes + error events per window
    static constexpr uint8_t kConfirmFrames = 3;
    static constexpr uint32_t kConsecutiveMs = 100;

    void start(bool fast, uint32_t now_ms) {
        fast_ = fast;
        restart(now_ms, 0);
        act0_valid_ = false;
    }

    // Every few ms. activity_total: running count of SBUS bytes + UART error
    // events (wraps). Returns true if the UART must now be switched to fast().
    HTB_IRAM bool tick(uint32_t now_ms, uint32_t activity_total) {
        if (!act0_valid_) {
            act0_ = activity_total;
            act0_valid_ = true;
        }
        if (have_frame_ && (now_ms - last_frame_ms_) < kWindowMs) {  // frames at this speed: fine
            win0_ms_ = now_ms;
            act0_ = activity_total;
            return false;
        }
        if ((now_ms - win0_ms_) < kWindowMs) return false;
        const bool busy = (activity_total - act0_) >= kMinActivity;
        if (!busy) {  // quiet line: keep the current speed
            win0_ms_ = now_ms;
            act0_ = activity_total;
            return false;
        }
        fast_ = !fast_;
        switches_++;
        restart(now_ms, activity_total);
        return true;
    }

    // A valid frame was parsed at the current speed. Returns true if it may be
    // used (speed confirmed).
    HTB_IRAM bool onFrame(uint32_t now_ms) {
        if (!locked_) {
            if (run_ > 0 && (now_ms - last_frame_ms_) > kConsecutiveMs) run_ = 0;
            if (++run_ >= kConfirmFrames) locked_ = true;
        }
        have_frame_ = true;
        last_frame_ms_ = now_ms;
        return locked_;
    }

    bool fast() const { return fast_; }
    bool locked() const { return locked_; }
    uint32_t switches() const { return switches_; }

   private:
    void restart(uint32_t now_ms, uint32_t act) {
        locked_ = false;
        run_ = 0;
        have_frame_ = false;
        win0_ms_ = now_ms;
        act0_ = act;
    }

    bool fast_ = false;
    bool locked_ = false;
    bool have_frame_ = false;
    bool act0_valid_ = false;
    uint8_t run_ = 0;
    uint32_t last_frame_ms_ = 0;
    uint32_t win0_ms_ = 0;
    uint32_t act0_ = 0;
    uint32_t switches_ = 0;
};

}  // namespace htb
