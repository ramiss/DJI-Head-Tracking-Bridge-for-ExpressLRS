// Edge hold for DJI head tracking (pure C++, host-testable).
//
// The O4's yaw and roll outputs wrap around: turn past one end of the range and
// the value flips to the other end within a frame or two. EdgeHold spots that
// flip and holds the axis at the edge it left, until the value flips back
// (the head comes back the same way it went).
//
// A flip is a change of more than kJumpUs within the last kWindow frames that
// crosses the middle: from more than kSideUs above centre to more than kSideUs
// below (or the reverse). A real head movement that fast (half the range in
// 20-30 ms) does not happen, so ordinary motion is never mistaken for a flip.
//
// Safety: the hold is dropped when SBUS is lost (reset()), and if the value
// comes back near the centre while held (only possible after turning a further
// half range past the edge), so the axis can never stay stuck at an edge.
//
// Diagnostics: every step of more than kBigStepUs records the raw values of
// the kTraceHalf frames before and after it, to see what the O4 really sends.
#pragma once

#include <stdint.h>

namespace htb {

class EdgeHold {
   public:
    static constexpr float kCenterUs = 1500.0f;
    static constexpr float kJumpUs = 500.0f;     // about half the O4 range (988..2012 us)
    static constexpr float kSideUs = 150.0f;     // both ends of a flip are this far off centre
    static constexpr float kReleaseUs = 100.0f;  // held, but back this close to centre: release
    static constexpr float kBigStepUs = 300.0f;  // diagnostics: record steps larger than this
    static constexpr int kWindow = 3;            // frames a flip may take
    static constexpr int kTraceHalf = 4;

    struct Diag {
        uint16_t flips = 0;       // flips detected (both directions)
        uint16_t big_steps = 0;   // steps > kBigStepUs between frames
        uint16_t max_step_us = 0; // largest frame-to-frame change seen
        uint16_t trace[2 * kTraceHalf] = {0};  // around the latest big step
        uint8_t trace_n = 0;      // valid entries in trace
    };

    // Forget recent values (not the hold): the next frame is not compared with
    // frames from before a pause (pitch freeze).
    void clearHistory() { n_ = 0; }

    void reset() {
        wraps_ = 0;
        n_ = 0;
        post_left_ = 0;
    }

    // One new SBUS frame for this axis (value in us). Returns the hold state:
    // +1 = held at the top edge, -1 = held at the bottom edge, 0 = not held.
    int8_t onFrame(float us);

    int8_t state() const { return wraps_ > 0 ? 1 : (wraps_ < 0 ? -1 : 0); }
    const Diag& diag() const { return diag_; }

   private:
    void diagStep(float us);

    int wraps_ = 0;  // >0: past the top edge, <0: past the bottom edge
    float hist_[kWindow] = {0};
    int n_ = 0;

    Diag diag_;
    uint16_t prev_ = 0;
    bool have_prev_ = false;
    uint16_t ring_[kTraceHalf - 1] = {0};
    int ring_pos_ = 0;
    int post_left_ = 0;
};

}  // namespace htb
