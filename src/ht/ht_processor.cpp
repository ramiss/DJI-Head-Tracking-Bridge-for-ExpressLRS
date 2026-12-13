#include "ht/ht_processor.h"

namespace htb {

namespace htmath {

HTB_IRAM float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

HTB_IRAM float normalize(float us, float mn, float ct, float mx) {
    us = clampf(us, mn, mx);
    if (us >= ct) return (mx > ct) ? (us - ct) / (mx - ct) : 0.0f;
    return (ct > mn) ? (us - ct) / (ct - mn) : 0.0f;
}

HTB_IRAM float denormalize(float n, float mn, float ct, float mx) {
    n = clampf(n, -1.0f, 1.0f);
    return n >= 0.0f ? ct + n * (mx - ct) : ct + n * (ct - mn);
}

// Deadband with rescale: output is continuous at |n| == db and reaches 1 at 1.
HTB_IRAM float deadband(float n, float db) {
    if (db <= 0.0f) return n;
    float a = n < 0.0f ? -n : n;
    if (a <= db) return 0.0f;
    float v = (a - db) / (1.0f - db);
    return n < 0.0f ? -v : v;
}

HTB_IRAM float expo(float n, float e) { return (1.0f - e) * n + e * n * n * n; }

}  // namespace htmath

using namespace htmath;

HTB_IRAM bool switchActive(const SwitchCfg& s, const uint16_t rc_raw[16]) {
    if (s.ch < 1 || s.ch > 16) return false;
    float us = clampf(crsf::rawToUs(rc_raw[s.ch - 1]), (float)kSwitchRangeMin, (float)kSwitchRangeMax);
    return us >= (float)s.min_us && us <= (float)s.max_us;
}

HTB_IRAM void HtProcessor::onSbusFrame(const SbusFrame& f, uint32_t now_us) {
    last_flags_ = f.flags;
    if (f.flags & sbus::FLAG_FAILSAFE) {
        latest_failsafe_ = true;  // do not use failsafe channel values
        return;
    }
    latest_failsafe_ = false;
    if (f.flags & sbus::FLAG_FRAME_LOST) {
        // The sender repeats old values. Keep following them, but they do not
        // count as fresh: a run longer than the SBUS timeout is SBUS lost
        // (e.g. goggles off), so the axes hold, then park at centre.
        if (!have_good_) return;
        for (int i = 0; i < 16; i++) sbus_raw_[i] = f.ch[i];
        sbus_new_ = true;
        return;
    }
    for (int i = 0; i < 16; i++) sbus_raw_[i] = f.ch[i];
    have_good_ = true;
    timed_out_ = false;
    last_good_us_ = now_us;
    sbus_new_ = true;
}

HTB_IRAM void HtProcessor::onRcFrame(const uint16_t rc_raw[16]) {
    if (!cfg_) return;
    disable_active_ = switchActive(cfg_->sw_disable, rc_raw);
    if (recenter_edge_.update(switchActive(cfg_->sw_recenter, rc_raw))) recenter_pending_ = true;
}

HTB_IRAM void HtProcessor::clearRecenter() {
    for (int i = 0; i < kNumAxes; i++) ax_[i].n_rc = 0.0f;
}

HTB_IRAM void HtProcessor::computeLive(int i) {
    const AxisCfg& a = cfg_->axis[i];
    AxisRt& r = ax_[i];
    uint8_t src = a.source_sbus_ch;
    if (src < 1 || src > 16) src = 1;
    float in_us = crsf::rawToUs(sbus_raw_[src - 1]);
    float n = normalize(in_us, a.in_min, a.in_center, a.in_max);
    if (r.hold) n = r.hold > 0 ? 1.0f : -1.0f;  // O4 flipped past an edge: stay at that edge
    if (a.reverse) n = -n;
    r.n_rev = n;
    n = clampf(n - r.n_rc, -1.0f, 1.0f);
    n = deadband(n, a.deadband);
    n = expo(n, a.expo);
    n = clampf(n * a.gain, -1.0f, 1.0f);
    r.live_us = denormalize(n, a.out_min, a.out_center, a.out_max);
    r.live_valid = true;
}

HTB_IRAM void HtProcessor::update(uint32_t now_us) {
    if (!cfg_) return;
    const Config& c = *cfg_;
    uint32_t dt = have_time_ ? (now_us - last_update_us_) : 0;
    have_time_ = true;
    last_update_us_ = now_us;

    // --- SBUS loss: timeout or failsafe -> hold -> park ---
    if (have_good_ && !timed_out_ && (now_us - last_good_us_) > (uint32_t)c.sbus_timeout_ms * 1000u)
        timed_out_ = true;  // cleared only by the next good frame
    bool lost = !have_good_ || latest_failsafe_ || timed_out_;
    if (lost && (!sbus_lost_ || !lost_since_valid_)) {
        lost_since_us_ = now_us;
        lost_since_valid_ = true;
        hold_expired_ = false;
    }
    sbus_lost_ = lost;
    if (!lost)
        hold_expired_ = false;
    else if (!hold_expired_ && (now_us - lost_since_us_) >= (uint32_t)c.sbus_hold_ms * 1000u)
        hold_expired_ = true;  // stays parked until SBUS is good again
    bool sbus_parked = lost && hold_expired_;

    // Pitch freeze: pitch beyond its input limits -> yaw and roll keep their
    // last values (the goggles flip them near the pitch extremes).
    {
        const bool was = frozen_;
        if (lost || !c.pitch_freeze) {
            frozen_ = false;
        } else if (sbus_new_) {
            const AxisCfg& p = c.axis[AXIS_PITCH];
            uint8_t ps = p.source_sbus_ch;
            if (ps < 1 || ps > 16) ps = 1;
            const float pu = crsf::rawToUs(sbus_raw_[ps - 1]);
            if (!frozen_)
                frozen_ = pu < (float)p.in_min || pu > (float)p.in_max;
            else
                frozen_ = !(pu >= (float)p.in_min + kFreezeHystUs && pu <= (float)p.in_max - kFreezeHystUs);
        }
        if (was && !frozen_) {
            // Do not compare post-freeze values with pre-freeze ones.
            ax_[AXIS_YAW].eh.clearHistory();
            ax_[AXIS_ROLL].eh.clearHistory();
        }
    }

    // Edge hold: fed once per new SBUS frame; dropped while SBUS is lost.
    for (int i = 0; i < kNumAxes; i++) {
        AxisRt& r = ax_[i];
        uint8_t src = c.axis[i].source_sbus_ch;
        if (src < 1 || src > 16) src = 1;
        if (lost || src != r.eh_src) {
            r.eh.reset();
            r.eh_src = src;
            r.hold = 0;
        } else if (sbus_new_ && !(frozen_ && i != AXIS_PITCH)) {
            int8_t h = r.eh.onFrame(crsf::rawToUs(sbus_raw_[src - 1]));
            r.hold = c.axis[i].edge_hold ? h : 0;
        }
    }

    if (have_good_) {
        for (int i = 0; i < kNumAxes; i++)
            if (!(frozen_ && i != AXIS_PITCH) || !ax_[i].live_valid) computeLive(i);
        sbus_new_ = false;
    }

    if (recenter_pending_ && !frozen_) {  // while frozen, wait: yaw/roll are stale
        recenter_pending_ = false;
        if (have_good_ && !lost) {
            for (int i = 0; i < kNumAxes; i++) {
                ax_[i].n_rc = ax_[i].n_rev;
                computeLive(i);
            }
        }
    }

    const float step = c.ramp_ms > 0 ? (float)dt / ((float)c.ramp_ms * 1000.0f) : 1.0f;
    for (int i = 0; i < kNumAxes; i++) {
        const AxisCfg& a = c.axis[i];
        AxisRt& r = ax_[i];

        bool parked = !c.ht_enabled || !a.enabled || sbus_parked || !r.live_valid;
        // Lock center only applies to an axis that is otherwise active.
        bool locked = disable_active_ && c.ht_enabled && a.enabled;
        auto ramp = [step](float& b, float target) {
            if (b < target) {
                b += step;
                if (b > target) b = target;
            } else if (b > target) {
                b -= step;
                if (b < target) b = target;
            }
        };
        ramp(r.blend, parked ? 1.0f : 0.0f);
        ramp(r.lock_blend, locked ? 1.0f : 0.0f);

        float park = clampf((float)a.out_center + (float)a.park_offset, a.out_min, a.out_max);
        float live = r.live_valid ? r.live_us : park;
        float normal = live * (1.0f - r.blend) + park * r.blend;
        float lock = clampf(kLockCenterUs + (float)c.lock_offset[i], a.out_min, a.out_max);
        r.out_us = normal * (1.0f - r.lock_blend) + lock * r.lock_blend;

        if (a.target_crsf_ch == 0)
            r.state = AXIS_STATE_NO_TARGET;
        else if (!c.ht_enabled || !a.enabled)
            r.state = AXIS_STATE_DISABLED;
        else if (disable_active_)
            r.state = AXIS_STATE_PARKED;  // lock center
        else if (lost)
            r.state = AXIS_STATE_SBUS_LOST;
        else
            r.state = AXIS_STATE_LIVE;
    }
}

HTB_IRAM void HtProcessor::buildPatch(crsf::PatchTable& t) const {
    for (int i = 0; i < crsf::RC_PAYLOAD_LEN; i++) {
        t.mask[i] = 0;
        t.val[i] = 0;
    }
    t.any = false;
    if (!cfg_ || !cfg_->ht_enabled) return;  // master off: pure transparent bridge
    for (int i = 0; i < kNumAxes; i++) {
        uint8_t tgt = cfg_->axis[i].target_crsf_ch;
        if (tgt < 1 || tgt > 16) continue;
        crsf::patchSetChannel(t, tgt - 1, crsf::usToRaw(ax_[i].out_us));
    }
}

HTB_IRAM void HtProcessor::axisLive(int i, AxisLive& o) const {
    const AxisRt& r = ax_[i];
    o.out_us = (uint16_t)(r.out_us + 0.5f);
    o.live_us = (uint16_t)(r.live_us + 0.5f);
    uint8_t src = cfg_ ? cfg_->axis[i].source_sbus_ch : 1;
    if (src < 1 || src > 16) src = 1;
    o.in_us = have_good_ ? (uint16_t)(crsf::rawToUs(sbus_raw_[src - 1]) + 0.5f) : 0;
    o.state = r.state;
    // Share of the output not following the head (park and/or lock center).
    const float away = 1.0f - (1.0f - r.blend) * (1.0f - r.lock_blend);
    o.blend_pct = (uint8_t)(away * 100.0f + 0.5f);
    o.n_rc = r.n_rc;
    const EdgeHold::Diag& d = r.eh.diag();
    o.hold = r.hold;
    o.flips = d.flips;
    o.big_steps = d.big_steps;
    o.max_step_us = d.max_step_us;
    o.trace_n = d.trace_n;
    for (int k = 0; k < 8; k++) o.trace[k] = d.trace[k];
}

}  // namespace htb
