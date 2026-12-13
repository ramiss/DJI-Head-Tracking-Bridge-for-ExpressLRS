// Head-tracking processing (pure C++). Runs on core 1.
//
// Per axis:  SBUS raw -> us -> clamp to input limits -> asymmetric normalise
// to [-1,1] -> reverse -> minus recenter offset -> deadband (rescaled) -> expo
// -> gain -> asymmetric map to output limits = "live" value.
// The injected value blends between live and the park position
// (out_center + park_offset) with a ramp, so there are no step changes.
// Lock center (the "disable" switch) blends that result towards true centre,
// 1500 us + lock_offset (clamped to the output limits), with the same ramp;
// recenter, out_center and park_offset do not apply to it.
#pragma once

#include <stdint.h>

#include "config/config_model.h"
#include "diag/live_status.h"
#include "ht/edge_hold.h"
#include "htb_attr.h"
#include "proto/crsf.h"
#include "proto/sbus.h"

namespace htb {

// Pure math helpers (exposed for tests).
namespace htmath {
float normalize(float us, float mn, float ct, float mx);    // clamps, -> [-1,1]
float denormalize(float n, float mn, float ct, float mx);   // [-1,1] -> us
float deadband(float n, float db);
float expo(float n, float e);
float clampf(float v, float lo, float hi);
}  // namespace htmath

// Switch evaluation: active while the channel (clamped to 900..2100 us) is
// within [min_us, max_us]. ch==0 -> never.
bool switchActive(const SwitchCfg& s, const uint16_t rc_raw[16]);

class EdgeDetector {
   public:
    // Returns true on an inactive->active transition. The first sample only
    // initialises (a switch that is already on at boot does not trigger).
    HTB_IRAM bool update(bool active) {
        bool rising = initialized_ && active && !last_;
        last_ = active;
        initialized_ = true;
        return rising;
    }
    void reset() { initialized_ = false; }
    bool state() const { return last_; }

   private:
    bool initialized_ = false;
    bool last_ = false;
};

class HtProcessor {
   public:
    void setConfig(const Config* cfg) { cfg_ = cfg; }

    // A complete SBUS frame was decoded.
    void onSbusFrame(const SbusFrame& f, uint32_t now_us);
    // A CRC-valid RC frame from the receiver (raw 11-bit channels).
    void onRcFrame(const uint16_t rc_raw[16]);

    HTB_IRAM void requestRecenter() { recenter_pending_ = true; }
    void clearRecenter();

    // Advance ramps/timeouts and recompute outputs. Call often (>= 1 kHz is
    // fine, at least once per RC frame).
    void update(uint32_t now_us);

    // Fill the patch table for the next RC frame.
    void buildPatch(crsf::PatchTable& t) const;

    // Status
    bool sbusLost() const { return sbus_lost_; }
    bool sbusEverGood() const { return have_good_; }
    bool disableActive() const { return disable_active_; }
    bool recenterSwitchActive() const { return recenter_edge_.state(); }
    const uint16_t* sbusRaw() const { return sbus_raw_; }
    uint8_t lastSbusFlags() const { return last_flags_; }
    uint32_t lastGoodUs() const { return last_good_us_; }
    void axisLive(int i, AxisLive& out) const;
    float outUs(int i) const { return ax_[i].out_us; }
    float liveUs(int i) const { return ax_[i].live_us; }
    float blend(int i) const { return ax_[i].blend; }
    float lockBlend(int i) const { return ax_[i].lock_blend; }
    static constexpr float kLockCenterUs = 1500.0f;
    float recenterOffset(int i) const { return ax_[i].n_rc; }
    int8_t edgeHold(int i) const { return ax_[i].hold; }
    bool pitchFrozen() const { return frozen_; }  // yaw/roll frozen (pitch beyond its limits)
    static constexpr float kFreezeHystUs = 10.0f;  // back inside the limit by this much to release

   private:
    struct AxisRt {
        float n_rev = 0.0f;    // normalised, after reverse (recenter capture point)
        float n_rc = 0.0f;     // recenter offset
        float live_us = 1500.0f;
        float out_us = 1500.0f;
        float blend = 1.0f;    // 0 = live, 1 = parked; start parked (no step at boot)
        float lock_blend = 0.0f;  // 0 = normal output, 1 = lock center position
        bool live_valid = false;
        uint8_t state = AXIS_STATE_SBUS_LOST;
        EdgeHold eh;
        int8_t hold = 0;   // applied hold (0 if edge hold is off for this axis)
        uint8_t eh_src = 0;
    };

    void computeLive(int i);

    const Config* cfg_ = nullptr;
    AxisRt ax_[kNumAxes];

    uint16_t sbus_raw_[16] = {0};
    uint8_t last_flags_ = 0;
    bool have_good_ = false;
    bool latest_failsafe_ = false;
    bool sbus_new_ = false;
    uint32_t last_good_us_ = 0;
    bool sbus_lost_ = true;
    uint32_t lost_since_us_ = 0;
    bool lost_since_valid_ = false;
    // Latched so the 32-bit microsecond clock wrapping (every ~71.6 min) can
    // never make a long-lost SBUS look fresh again.
    bool timed_out_ = false;
    bool hold_expired_ = false;

    bool disable_active_ = false;
    EdgeDetector recenter_edge_;
    bool recenter_pending_ = false;

    bool frozen_ = false;

    bool have_time_ = false;
    uint32_t last_update_us_ = 0;
};

}  // namespace htb
