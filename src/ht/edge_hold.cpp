// See edge_hold.h. Out of line: IRAM functions must not be inline.
#include "ht/edge_hold.h"

#include "htb_attr.h"

namespace htb {

HTB_IRAM int8_t EdgeHold::onFrame(float us) {
    diagStep(us);

    // Flip detection against the last kWindow frames.
    for (int i = 0; i < n_; i++) {
        const float h = hist_[i];
        if (h - us > kJumpUs && h > kCenterUs + kSideUs && us < kCenterUs - kSideUs) {
            wraps_ = wraps_ < 100 ? wraps_ + 1 : wraps_;  // went over the top
            if (diag_.flips < 65535) diag_.flips++;
            n_ = 0;
            break;
        }
        if (us - h > kJumpUs && h < kCenterUs - kSideUs && us > kCenterUs + kSideUs) {
            wraps_ = wraps_ > -100 ? wraps_ - 1 : wraps_;  // went under the bottom
            if (diag_.flips < 65535) diag_.flips++;
            n_ = 0;
            break;
        }
    }
    // Held, yet the value is back near the centre: do not stay stuck.
    if (wraps_ != 0 && us > kCenterUs - kReleaseUs && us < kCenterUs + kReleaseUs) wraps_ = 0;

    // History (newest last).
    if (n_ == kWindow) {
        for (int i = 1; i < kWindow; i++) hist_[i - 1] = hist_[i];
        n_--;
    }
    hist_[n_++] = us;
    return state();
}

HTB_IRAM void EdgeHold::diagStep(float us) {
    const uint16_t v = us < 0.0f ? 0 : (us > 65535.0f ? 65535 : (uint16_t)(us + 0.5f));
    if (have_prev_) {
        const int d = (int)v - (int)prev_;
        const uint16_t a = (uint16_t)(d < 0 ? -d : d);
        if (a > diag_.max_step_us) diag_.max_step_us = a;
        if (a > kBigStepUs && diag_.big_steps < 65535) diag_.big_steps++;
        if (a > kBigStepUs && post_left_ == 0) {
            // Frames before the step, oldest first, then this one.
            int k = 0;
            for (int i = 0; i < kTraceHalf - 1; i++) {
                const int idx = (ring_pos_ + i + 1) % (kTraceHalf - 1);
                diag_.trace[k++] = ring_[idx];
            }
            diag_.trace[k++] = v;
            diag_.trace_n = (uint8_t)k;
            post_left_ = kTraceHalf;
        } else if (post_left_ > 0) {
            diag_.trace[diag_.trace_n++] = v;
            post_left_--;
        }
    }
    // Ring of the last kTraceHalf-1 values (before the current one).
    ring_pos_ = (ring_pos_ + 1) % (kTraceHalf - 1);
    ring_[ring_pos_] = v;
    prev_ = v;
    have_prev_ = true;
}

}  // namespace htb
