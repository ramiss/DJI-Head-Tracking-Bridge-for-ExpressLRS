// Head-tracking pipeline, switches and arm-state tests.
#include <math.h>
#include <initializer_list>
#include <unity.h>

#include "ht/arm_state.h"
#include "ht/ht_processor.h"
#include "proto/crsf.h"

using namespace htb;
using namespace htb::htmath;

void setUp() {}
void tearDown() {}

static Config cfg;
static HtProcessor ht;
static uint32_t now_us;

static void reset() {
    cfg = defaultConfig();
    cfg.axis[AXIS_PITCH].target_crsf_ch = 6;
    cfg.axis[AXIS_YAW].target_crsf_ch = 7;
    cfg.axis[AXIS_ROLL].target_crsf_ch = 8;
    for (int i = 0; i < kNumAxes; i++) cfg.axis[i].gain = 1.0f;  // pipeline tests use unity gain
    ht = HtProcessor();
    ht.setConfig(&cfg);
    now_us = 1000000;
}

static SbusFrame sbusUs(float pitch_us, float yaw_us, float roll_us, uint8_t flags = 0) {
    SbusFrame f{};
    for (int i = 0; i < 16; i++) f.ch[i] = 992;
    f.ch[13] = crsf::usToRaw(pitch_us);  // default sources 14/15/16 (1-based)
    f.ch[14] = crsf::usToRaw(yaw_us);
    f.ch[15] = crsf::usToRaw(roll_us);
    f.flags = flags;
    return f;
}

// Advance time in 1 ms steps, feeding an SBUS frame every 7 ms if given.
static void run(uint32_t ms, const SbusFrame* f = nullptr) {
    for (uint32_t i = 0; i < ms; i++) {
        now_us += 1000;
        if (f && (i % 7) == 0) ht.onSbusFrame(*f, now_us);
        ht.update(now_us);
    }
}

// ---- math ------------------------------------------------------------------
static void test_normalize_asymmetric() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, normalize(1400, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.0f, normalize(2000, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, -1.0f, normalize(1000, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.5f, normalize(1700, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.5f, normalize(1200, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.0f, normalize(2500, 1000, 1400, 2000));  // clamp
    TEST_ASSERT_FLOAT_WITHIN(1e-5, -1.0f, normalize(500, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1700.0f, denormalize(0.5f, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1200.0f, denormalize(-0.5f, 1000, 1400, 2000));
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 2000.0f, denormalize(3.0f, 1000, 1400, 2000));
}

static void test_deadband_continuity() {
    const float db = 0.1f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, deadband(0.05f, db));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, deadband(-0.1f, db));
    TEST_ASSERT_FLOAT_WITHIN(2e-4, 0.0f, deadband(0.1001f, db));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, deadband(1.0f, db));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, deadband(-1.0f, db));
    // Continuous and monotonic across the whole range.
    float prev = deadband(-1.0f, db);
    for (int i = -1000; i <= 1000; i++) {
        float v = deadband(i / 1000.0f, db);
        TEST_ASSERT_TRUE(v >= prev - 1e-6f);
        TEST_ASSERT_TRUE(fabsf(v - prev) < 0.0021f);
        prev = v;
    }
}

static void test_expo() {
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, expo(0.5f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.125f, expo(0.5f, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, expo(1.0f, 0.7f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, expo(-1.0f, 0.7f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.3125f, expo(-0.5f, 0.5f));
}

// ---- pipeline ------------------------------------------------------------------
static void test_boot_starts_parked_then_ramps_live() {
    reset();
    run(1);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));  // park, no step
    SbusFrame f = sbusUs(1500, 1756, 1500);  // yaw at +0.5
    run(1, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1756.0f, ht.liveUs(AXIS_YAW));
    TEST_ASSERT_TRUE(ht.outUs(AXIS_YAW) < 1510.0f);  // ramping, not stepped
    run(150, &f);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 1500.0f + 0.5f * 256.0f, ht.outUs(AXIS_YAW));  // ~half way
    run(200, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 1756.0f, ht.outUs(AXIS_YAW));
}

static void test_ramp_timing_full_scale() {
    reset();
    cfg.ramp_ms = 300;
    SbusFrame f = sbusUs(1500, 1500, 1500);
    run(400, &f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ht.blend(AXIS_PITCH));
    cfg.axis[AXIS_PITCH].enabled = false;
    run(150, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, ht.blend(AXIS_PITCH));
    run(150, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, ht.blend(AXIS_PITCH));
    // Max change per 1 ms step is bounded (no steps).
    cfg.axis[AXIS_PITCH].enabled = true;
    SbusFrame g = sbusUs(2012, 1500, 1500);
    float prev = ht.outUs(AXIS_PITCH);
    for (int i = 0; i < 400; i++) {
        run(1, &g);
        float v = ht.outUs(AXIS_PITCH);
        TEST_ASSERT_TRUE(fabsf(v - prev) <= 512.0f / 300.0f + 0.01f);
        prev = v;
    }
}

static void test_reverse_gain_limits() {
    reset();
    AxisCfg& a = cfg.axis[AXIS_PITCH];
    a.reverse = true;
    a.gain = 2.0f;
    a.out_min = 1100;
    a.out_center = 1400;
    a.out_max = 1900;
    SbusFrame f = sbusUs(1500 - 128, 1500, 1500);  // n = -0.25 -> rev +0.25 -> gain 0.5
    run(500, &f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1400 + 0.5f * 500, ht.outUs(AXIS_PITCH));
    f = sbusUs(1100, 1500, 1500);  // n=-0.78 -> rev +0.78 -> gain clamps 1
    run(50, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1900.0f, ht.liveUs(AXIS_PITCH));
}

static void test_asymmetric_input_limits() {
    reset();
    AxisCfg& a = cfg.axis[AXIS_ROLL];
    a.in_min = 1000;
    a.in_center = 1600;
    a.in_max = 1800;
    SbusFrame f = sbusUs(1500, 1500, 1700);  // +0.5
    run(10, &f);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 1500 + 0.5f * 512, ht.liveUs(AXIS_ROLL));
    f = sbusUs(1500, 1500, 1300);  // -0.5
    run(10, &f);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 1500 - 0.5f * 512, ht.liveUs(AXIS_ROLL));
}

static void test_recenter_and_clear() {
    reset();
    SbusFrame f = sbusUs(1600, 1500, 1500);
    run(400, &f);
    TEST_ASSERT_TRUE(ht.liveUs(AXIS_PITCH) > 1590.0f);
    ht.requestRecenter();
    run(1, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.liveUs(AXIS_PITCH));
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0f / 512.0f, ht.recenterOffset(AXIS_PITCH));
    ht.clearRecenter();
    run(1, &f);
    TEST_ASSERT_TRUE(ht.liveUs(AXIS_PITCH) > 1590.0f);
}

static void test_recenter_switch_edge() {
    reset();
    cfg.sw_recenter = {9, 1700, 2100};
    SbusFrame f = sbusUs(1600, 1500, 1500);
    run(400, &f);
    uint16_t rc[16];
    for (auto& v : rc) v = 992;
    rc[8] = crsf::usToRaw(2000);  // switch already ON at first sample: no trigger
    ht.onRcFrame(rc);
    run(1, &f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ht.recenterOffset(AXIS_PITCH));
    rc[8] = crsf::usToRaw(1000);
    ht.onRcFrame(rc);
    run(1, &f);
    rc[8] = crsf::usToRaw(2000);  // rising edge
    ht.onRcFrame(rc);
    run(1, &f);
    TEST_ASSERT_TRUE(ht.recenterOffset(AXIS_PITCH) > 0.1f);
}

static void test_lock_center_true_1500_plus_offset() {
    reset();
    cfg.sw_disable = {10, 1700, 2100};
    // None of these may move the lock position.
    cfg.axis[AXIS_YAW].park_offset = -100;
    cfg.axis[AXIS_YAW].out_center = 1550;
    cfg.axis[AXIS_PITCH].out_center = 1450;
    cfg.lock_offset[AXIS_ROLL] = 40;
    SbusFrame f = sbusUs(1600, 1800, 1500);
    run(400, &f);
    ht.requestRecenter();  // recenter offset must not apply either
    run(1, &f);
    f = sbusUs(1700, 1800, 1500);
    run(10, &f);
    uint16_t rc[16];
    for (auto& v : rc) v = 992;
    rc[9] = crsf::usToRaw(1900);
    ht.onRcFrame(rc);
    run(400, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_PITCH));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1540.0f, ht.outUs(AXIS_ROLL));
    AxisLive al;
    ht.axisLive(AXIS_YAW, al);
    TEST_ASSERT_EQUAL(AXIS_STATE_PARKED, al.state);
    TEST_ASSERT_EQUAL(100, al.blend_pct);
    // Lock position clamps to output limits.
    cfg.lock_offset[AXIS_YAW] = 500;
    cfg.axis[AXIS_YAW].out_max = 1800;
    run(400, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1800.0f, ht.outUs(AXIS_YAW));
    // Release -> back to live, ramped.
    rc[9] = crsf::usToRaw(1100);
    ht.onRcFrame(rc);
    run(5, &f);
    TEST_ASSERT_TRUE(ht.outUs(AXIS_YAW) > 1700.0f);
}

static void test_sbus_timeout_hold_then_park() {
    reset();
    cfg.sbus_timeout_ms = 100;
    cfg.sbus_hold_ms = 500;
    cfg.ramp_ms = 300;
    SbusFrame f = sbusUs(1500, 1800, 1500);
    run(400, &f);
    float live = ht.outUs(AXIS_YAW);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1800.0f, live);
    run(90);  // frames stop
    TEST_ASSERT_FALSE(ht.sbusLost());
    run(20);  // timeout passed
    TEST_ASSERT_TRUE(ht.sbusLost());
    run(470);  // still holding
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1800.0f, ht.outUs(AXIS_YAW));
    run(40);  // hold elapsed, ramp begins
    TEST_ASSERT_TRUE(ht.outUs(AXIS_YAW) < 1800.0f);
    run(300);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));
    // Recovery: ramp back.
    run(1, &f);
    TEST_ASSERT_FALSE(ht.sbusLost());
    TEST_ASSERT_TRUE(ht.outUs(AXIS_YAW) < 1510.0f);
    run(320, &f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1800.0f, ht.outUs(AXIS_YAW));
}

// The us clock wraps every 2^32 us (~71.6 min). SBUS lost for longer than that
// must stay lost and parked: no brief return to the stale live value.
static void test_sbus_lost_survives_clock_wrap() {
    reset();
    cfg.sbus_timeout_ms = 100;
    cfg.sbus_hold_ms = 500;
    cfg.ramp_ms = 300;
    SbusFrame f = sbusUs(1500, 1800, 1500);
    run(400, &f);
    const uint32_t last_frame = now_us;
    run(2000);  // lost, held, parked
    TEST_ASSERT_TRUE(ht.sbusLost());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));
    // Jump in 1 s steps to just before the clock is back at last_frame...
    while ((uint32_t)(last_frame - now_us) > 3000000u) {
        now_us += 1000000;
        ht.update(now_us);
    }
    // ...then walk through the window where (now - last_good) looks small.
    for (int i = 0; i < 4000; i++) {
        now_us += 1000;
        ht.update(now_us);
        TEST_ASSERT_TRUE(ht.sbusLost());
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));
    }
    // A good frame still recovers normally.
    run(400, &f);
    TEST_ASSERT_FALSE(ht.sbusLost());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1800.0f, ht.outUs(AXIS_YAW));
}

// Resolution: with neutral settings (same in/out limits, gain 1, no deadband or
// expo), every SBUS raw value inside the limits comes out as the identical
// 11-bit CRSF value. No step is lost or merged on the way through the float math.
static void test_neutral_pipeline_is_bit_exact() {
    reset();
    cfg.ramp_ms = 0;
    SbusFrame f = sbusUs(1500, 1500, 1500);
    run(50, &f);
    for (uint16_t raw = 173; raw <= 1811; raw++) {  // 988.125 .. 2011.875 us
        f.ch[13] = raw;                             // pitch source = SBUS CH14
        now_us += 1000;
        ht.onSbusFrame(f, now_us);
        ht.update(now_us);
        TEST_ASSERT_EQUAL_UINT16(raw, crsf::usToRaw(ht.outUs(AXIS_PITCH)));
    }
}

static void test_sbus_failsafe_flag_is_lost_and_values_ignored() {
    reset();
    SbusFrame f = sbusUs(1500, 1700, 1500);
    run(400, &f);
    SbusFrame fs = sbusUs(1500, 1000, 1500, sbus::FLAG_FAILSAFE);
    run(1, &fs);
    TEST_ASSERT_TRUE(ht.sbusLost());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1700.0f, ht.liveUs(AXIS_YAW));  // failsafe values not used
    run(900, &fs);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(AXIS_YAW));
}

static void test_frame_lost_flag_alone_is_not_lost() {
    // Occasional frame-lost flags between good frames: still live.
    reset();
    SbusFrame g = sbusUs(1500, 1700, 1500);
    SbusFrame l = sbusUs(1500, 1700, 1500, sbus::FLAG_FRAME_LOST);
    run(400, &g);
    for (int k = 0; k < 20; k++) {
        run(30, &l);
        run(10, &g);
    }
    TEST_ASSERT_FALSE(ht.sbusLost());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1700.0f, ht.outUs(AXIS_YAW));
}

static void test_sustained_frame_lost_parks_at_centre() {
    // Goggles off: the O4 keeps sending old values flagged frame-lost.
    reset();
    SbusFrame g = sbusUs(1700, 1800, 1300);
    SbusFrame l = sbusUs(1700, 1800, 1300, sbus::FLAG_FRAME_LOST);
    run(400, &g);
    run(cfg.sbus_timeout_ms + 20, &l);
    TEST_ASSERT_TRUE(ht.sbusLost());
    run(cfg.sbus_hold_ms + cfg.ramp_ms + 50, &l);
    for (int i = 0; i < kNumAxes; i++) TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, ht.outUs(i));
    run(100, &g);  // goggles back
    TEST_ASSERT_FALSE(ht.sbusLost());
}

static void test_frame_lost_before_any_good_frame_is_ignored() {
    reset();
    SbusFrame l = sbusUs(1700, 1800, 1300, sbus::FLAG_FRAME_LOST);
    run(400, &l);
    TEST_ASSERT_FALSE(ht.sbusEverGood());
    TEST_ASSERT_TRUE(ht.sbusLost());
}

// ---- pitch freeze -----------------------------------------------------------
static void frames3(float p, float y, float r, int n = 1) {
    SbusFrame f = sbusUs(p, y, r);
    for (int k = 0; k < n; k++) run(10, &f);
}

static void pitchFreezeSetup() {
    reset();
    cfg.ramp_ms = 20;
    cfg.axis[AXIS_PITCH].in_min = 1200;
    cfg.axis[AXIS_PITCH].in_max = 1800;
    frames3(1500, 1500, 1500, 50);  // live
}

static void test_pitch_freeze_holds_yaw_roll_beyond_pitch_limits() {
    pitchFreezeSetup();
    frames3(1700, 1600, 1450, 5);
    const float y = ht.outUs(AXIS_YAW), r = ht.outUs(AXIS_ROLL);
    frames3(1850, 1600, 1450, 2);              // pitch beyond max
    TEST_ASSERT_TRUE(ht.pitchFrozen());
    frames3(1900, 1010, 1990, 10);             // goggles flip yaw/roll
    TEST_ASSERT_FLOAT_WITHIN(0.5f, y, ht.outUs(AXIS_YAW));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, r, ht.outUs(AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, (float)cfg.axis[AXIS_PITCH].out_max, ht.outUs(AXIS_PITCH));  // pitch still follows (clamped)
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_YAW));  // the flip is not an edge flip
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_ROLL));
    frames3(1795, 1620, 1440, 2);              // inside, but within the hysteresis
    TEST_ASSERT_TRUE(ht.pitchFrozen());
    frames3(1780, 1620, 1440, 2);              // back in range
    TEST_ASSERT_FALSE(ht.pitchFrozen());
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_YAW));
    TEST_ASSERT_FALSE(fabsf(ht.outUs(AXIS_YAW) - y) < 0.5f);  // follows again
}

static void test_pitch_freeze_low_side_and_disabled() {
    pitchFreezeSetup();
    frames3(1150, 1600, 1500, 2);
    TEST_ASSERT_TRUE(ht.pitchFrozen());
    cfg.pitch_freeze = false;
    frames3(1150, 1700, 1500, 2);
    TEST_ASSERT_FALSE(ht.pitchFrozen());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1700.0f, ht.outUs(AXIS_YAW));  // follows (unity gain, default yaw limits)
}

static void test_pitch_freeze_defers_recenter() {
    pitchFreezeSetup();
    frames3(1850, 1600, 1500, 2);
    TEST_ASSERT_TRUE(ht.pitchFrozen());
    ht.requestRecenter();
    frames3(1900, 1010, 1990, 3);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, ht.recenterOffset(AXIS_YAW));  // not captured while frozen
    frames3(1500, 1600, 1500, 2);
    TEST_ASSERT_FALSE(ht.pitchFrozen());
    TEST_ASSERT_TRUE(ht.recenterOffset(AXIS_YAW) > 0.1f);  // captured after release, from fresh values
}

static void test_patch_table_and_master_disable() {
    reset();
    SbusFrame f = sbusUs(1500, 1756, 1500);
    run(400, &f);
    crsf::PatchTable t;
    ht.buildPatch(t);
    TEST_ASSERT_TRUE(t.any);
    uint8_t p[22] = {0};
    for (int i = 0; i < 22; i++) p[i] = (uint8_t)((p[i] & ~t.mask[i]) | t.val[i]);
    uint16_t ch[16];
    crsf::unpackChannels(p, ch);
    TEST_ASSERT_EQUAL_UINT16(crsf::usToRaw(1756), ch[6]);  // yaw -> CH7
    TEST_ASSERT_EQUAL_UINT16(992, ch[5]);                  // pitch -> CH6 centre
    TEST_ASSERT_EQUAL_UINT16(0, ch[0]);                    // untouched
    cfg.ht_enabled = false;
    run(1, &f);
    ht.buildPatch(t);
    TEST_ASSERT_FALSE(t.any);
    for (int i = 0; i < 22; i++) TEST_ASSERT_EQUAL_HEX8(0, t.mask[i]);
}

static void test_no_target_not_patched() {
    reset();
    cfg.axis[AXIS_PITCH].target_crsf_ch = 0;
    cfg.axis[AXIS_YAW].target_crsf_ch = 0;
    cfg.axis[AXIS_ROLL].target_crsf_ch = 0;
    run(10);
    crsf::PatchTable t;
    ht.buildPatch(t);
    TEST_ASSERT_FALSE(t.any);
}

// ---- switches ------------------------------------------------------------------
static void test_switch_range() {
    uint16_t rc[16];
    for (auto& v : rc) v = 992;
    SwitchCfg s{5, 1300, 1700};
    rc[4] = crsf::usToRaw(1500);
    TEST_ASSERT_TRUE(switchActive(s, rc));
    rc[4] = crsf::usToRaw(1300);  // inclusive
    TEST_ASSERT_TRUE(switchActive(s, rc));
    rc[4] = crsf::usToRaw(1280);
    TEST_ASSERT_FALSE(switchActive(s, rc));
    rc[4] = crsf::usToRaw(1720);
    TEST_ASSERT_FALSE(switchActive(s, rc));
    // Values beyond 900..2100 count as the range end (like Betaflight).
    s = {5, 1700, 2100};
    rc[4] = 1811;  // ~2115 us
    TEST_ASSERT_TRUE(switchActive(s, rc));
    s = {5, 900, 1300};
    rc[4] = 172;  // ~988 us
    TEST_ASSERT_TRUE(switchActive(s, rc));
    rc[4] = 0;  // ~880 us
    TEST_ASSERT_TRUE(switchActive(s, rc));
    s.ch = 0;
    TEST_ASSERT_FALSE(switchActive(s, rc));
}

static void test_three_position_switch_shared_channel() {
    reset();
    cfg.sw_recenter = {9, 1700, 2100};
    cfg.sw_disable = {9, 900, 1300};
    SbusFrame f = sbusUs(1600, 1500, 1500);
    run(400, &f);
    uint16_t rc[16];
    for (auto& v : rc) v = 992;
    rc[8] = crsf::usToRaw(1500);  // middle: neither
    ht.onRcFrame(rc);
    run(1, &f);
    TEST_ASSERT_FALSE(ht.disableActive());
    TEST_ASSERT_FALSE(ht.recenterSwitchActive());
    rc[8] = crsf::usToRaw(2000);  // up: recenter
    ht.onRcFrame(rc);
    run(1, &f);
    TEST_ASSERT_TRUE(ht.recenterOffset(AXIS_PITCH) > 0.1f);
    TEST_ASSERT_FALSE(ht.disableActive());
    rc[8] = crsf::usToRaw(1000);  // down: lock center
    ht.onRcFrame(rc);
    run(1, &f);
    TEST_ASSERT_TRUE(ht.disableActive());
    TEST_ASSERT_FALSE(ht.recenterSwitchActive());
}

static void test_edge_detector() {
    EdgeDetector e;
    TEST_ASSERT_FALSE(e.update(true));  // initial state only
    TEST_ASSERT_FALSE(e.update(true));
    TEST_ASSERT_FALSE(e.update(false));
    TEST_ASSERT_TRUE(e.update(true));
    TEST_ASSERT_FALSE(e.update(true));
}

// ---- arm state -----------------------------------------------------------------
static void test_flight_mode_hint() {
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("ACRO*"));
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("ANGL!"));
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("HOR?"));
    TEST_ASSERT_TRUE(flightModeIndicatesArmed("ACRO"));
    TEST_ASSERT_TRUE(flightModeIndicatesArmed("AIR"));
    TEST_ASSERT_TRUE(flightModeIndicatesArmed("!FS!"));  // failsafe: conservative
    TEST_ASSERT_FALSE(flightModeIndicatesArmed(""));
    // INAV disarmed strings
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("OK"));
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("WAIT"));
    TEST_ASSERT_FALSE(flightModeIndicatesArmed("!ERR"));
    TEST_ASSERT_TRUE(flightModeIndicatesArmed("ANGL"));
    TEST_ASSERT_TRUE(flightModeIsDisarmMarker("MANU*"));   // ArduPilot with the '*' option
    TEST_ASSERT_FALSE(flightModeIsDisarmMarker("MANU"));
    TEST_ASSERT_FALSE(flightModeIsDisarmMarker("!FS!"));
}

static void test_fm_hint_needs_a_disarm_marker_first() {
    // ArduPilot without the '*' option: "MANU" both disarmed and armed.
    ArmTracker a;
    a.onRcFrame(false, 100);
    a.onFlightMode("MANU", 100);
    a.update(100, true);
    TEST_ASSERT_FALSE(a.fmLearned());
    TEST_ASSERT_FALSE(a.armed());  // not stuck "armed"
    // INAV: disarmed "OK" teaches it, then "ACRO" counts as armed.
    ArmTracker b;
    b.onRcFrame(false, 100);
    b.onFlightMode("OK", 100);
    b.update(100, true);
    TEST_ASSERT_TRUE(b.fmLearned());
    TEST_ASSERT_FALSE(b.armed());
    b.onFlightMode("ACRO", 200);
    b.onRcFrame(false, 200);
    b.update(200, true);
    TEST_ASSERT_TRUE(b.armed());
}

static void test_arm_tracker() {
    ArmTracker a;
    a.update(0, false);
    TEST_ASSERT_FALSE(a.linkUp());
    TEST_ASSERT_FALSE(a.armed());
    a.onRcFrame(true, 100);
    a.update(100, false);
    TEST_ASSERT_TRUE(a.linkUp());
    TEST_ASSERT_TRUE(a.armed());
    a.update(100 + kLinkTimeoutMs + 1, false);
    TEST_ASSERT_FALSE(a.linkUp());
    TEST_ASSERT_FALSE(a.armed());
    // FM hint ORs in when enabled (after a disarm marker has been seen).
    a.onFlightMode("ACRO*", 1990);
    a.onRcFrame(false, 2000);
    a.onFlightMode("ACRO", 2000);
    a.update(2000, false);
    TEST_ASSERT_FALSE(a.armed());
    a.update(2000, true);
    TEST_ASSERT_TRUE(a.armed());
    a.onFlightMode("ACRO*", 2010);
    a.update(2010, true);
    TEST_ASSERT_FALSE(a.armed());
}

// ---- edge hold (O4 flip) ----------------------------------------------------
#include "ht/edge_hold.h"

static int8_t feed(EdgeHold& e, std::initializer_list<float> v) {
    int8_t h = 0;
    for (float x : v) h = e.onFrame(x);
    return h;
}

static void test_edge_hold_smooth_sweep_never_holds() {
    EdgeHold e;
    for (int us = 1000; us <= 2000; us += 25) TEST_ASSERT_EQUAL_INT8(0, e.onFrame((float)us));
    for (int us = 2000; us >= 1000; us -= 40) TEST_ASSERT_EQUAL_INT8(0, e.onFrame((float)us));
    TEST_ASSERT_EQUAL_UINT16(0, e.diag().flips);
}

static void test_edge_hold_flip_over_top_holds_until_flip_back() {
    EdgeHold e;
    TEST_ASSERT_EQUAL_INT8(0, feed(e, {1900, 1950, 1990}));
    TEST_ASSERT_EQUAL_INT8(1, e.onFrame(1010));            // flipped to the bottom
    TEST_ASSERT_EQUAL_INT8(1, feed(e, {1030, 1080, 1120, 1060, 1015}));  // still past the top
    TEST_ASSERT_EQUAL_INT8(0, e.onFrame(1992));            // came back over the top
    TEST_ASSERT_EQUAL_INT8(0, feed(e, {1950, 1800, 1600}));
    TEST_ASSERT_EQUAL_UINT16(2, e.diag().flips);
}

static void test_edge_hold_flip_under_bottom() {
    EdgeHold e;
    feed(e, {1100, 1050, 1005});
    TEST_ASSERT_EQUAL_INT8(-1, e.onFrame(1995));
    TEST_ASSERT_EQUAL_INT8(-1, e.onFrame(1950));
    TEST_ASSERT_EQUAL_INT8(0, e.onFrame(1008));
}

static void test_edge_hold_flip_spread_over_frames() {
    EdgeHold e;
    feed(e, {1950, 1995});
    TEST_ASSERT_EQUAL_INT8(1, feed(e, {1500, 1005}));  // one in-between frame
}

static void test_edge_hold_released_near_centre() {
    EdgeHold e;
    feed(e, {1990});
    TEST_ASSERT_EQUAL_INT8(1, e.onFrame(1010));
    TEST_ASSERT_EQUAL_INT8(1, feed(e, {1100, 1200, 1300, 1390}));
    TEST_ASSERT_EQUAL_INT8(0, e.onFrame(1450));  // never stuck at the edge
}

static void test_edge_hold_reset_drops_hold() {
    EdgeHold e;
    feed(e, {1990, 1010});
    TEST_ASSERT_EQUAL_INT8(1, e.state());
    e.reset();
    TEST_ASSERT_EQUAL_INT8(0, e.state());
    TEST_ASSERT_EQUAL_INT8(0, e.onFrame(1010));
}

static void test_edge_hold_diag_trace() {
    EdgeHold e;
    feed(e, {1900, 1940, 1970, 1990, 1010, 1020, 1030, 1040, 1050});
    const EdgeHold::Diag& d = e.diag();
    TEST_ASSERT_EQUAL_UINT8(8, d.trace_n);
    const uint16_t want[8] = {1940, 1970, 1990, 1010, 1020, 1030, 1040, 1050};
    TEST_ASSERT_EQUAL_UINT16_ARRAY(want, d.trace, 8);
    TEST_ASSERT_EQUAL_UINT16(1, d.big_steps);
    TEST_ASSERT_EQUAL_UINT16(980, d.max_step_us);
}

static void yawFrames(std::initializer_list<float> v) {
    for (float y : v) {
        SbusFrame f = sbusUs(1500, y, 1500);
        run(10, &f);
    }
}

static void test_processor_edge_hold_keeps_yaw_at_edge() {
    reset();
    cfg.ramp_ms = 0;
    yawFrames({1500, 1800, 1950, 2012});
    TEST_ASSERT_FLOAT_WITHIN(2.0f, (float)cfg.axis[AXIS_YAW].out_max, ht.outUs(AXIS_YAW));
    yawFrames({990, 1050, 1100});
    TEST_ASSERT_FLOAT_WITHIN(2.0f, (float)cfg.axis[AXIS_YAW].out_max, ht.outUs(AXIS_YAW));  // held, no flip
    TEST_ASSERT_EQUAL_INT8(1, ht.edgeHold(AXIS_YAW));
    yawFrames({2000, 1900});
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_YAW));
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 1900.0f, ht.outUs(AXIS_YAW));  // follows again (default limits)
}

static void test_processor_edge_hold_off_follows_flip() {
    reset();
    cfg.ramp_ms = 0;
    cfg.axis[AXIS_YAW].edge_hold = false;
    yawFrames({1500, 1800, 1950, 2012, 988});
    TEST_ASSERT_FLOAT_WITHIN(2.0f, (float)cfg.axis[AXIS_YAW].out_min, ht.outUs(AXIS_YAW));
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_YAW));
}

static void test_processor_edge_hold_dropped_on_sbus_loss() {
    reset();
    cfg.ramp_ms = 0;
    yawFrames({1950, 2000, 1000});
    TEST_ASSERT_EQUAL_INT8(1, ht.edgeHold(AXIS_YAW));
    run(cfg.sbus_timeout_ms + 20);  // no frames: lost
    TEST_ASSERT_EQUAL_INT8(0, ht.edgeHold(AXIS_YAW));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_normalize_asymmetric);
    RUN_TEST(test_deadband_continuity);
    RUN_TEST(test_expo);
    RUN_TEST(test_boot_starts_parked_then_ramps_live);
    RUN_TEST(test_ramp_timing_full_scale);
    RUN_TEST(test_reverse_gain_limits);
    RUN_TEST(test_asymmetric_input_limits);
    RUN_TEST(test_recenter_and_clear);
    RUN_TEST(test_recenter_switch_edge);
    RUN_TEST(test_lock_center_true_1500_plus_offset);
    RUN_TEST(test_sbus_timeout_hold_then_park);
    RUN_TEST(test_sbus_lost_survives_clock_wrap);
    RUN_TEST(test_neutral_pipeline_is_bit_exact);
    RUN_TEST(test_sbus_failsafe_flag_is_lost_and_values_ignored);
    RUN_TEST(test_frame_lost_flag_alone_is_not_lost);
    RUN_TEST(test_sustained_frame_lost_parks_at_centre);
    RUN_TEST(test_frame_lost_before_any_good_frame_is_ignored);
    RUN_TEST(test_pitch_freeze_holds_yaw_roll_beyond_pitch_limits);
    RUN_TEST(test_pitch_freeze_low_side_and_disabled);
    RUN_TEST(test_pitch_freeze_defers_recenter);
    RUN_TEST(test_patch_table_and_master_disable);
    RUN_TEST(test_no_target_not_patched);
    RUN_TEST(test_switch_range);
    RUN_TEST(test_three_position_switch_shared_channel);
    RUN_TEST(test_edge_detector);
    RUN_TEST(test_flight_mode_hint);
    RUN_TEST(test_fm_hint_needs_a_disarm_marker_first);
    RUN_TEST(test_arm_tracker);
    RUN_TEST(test_edge_hold_smooth_sweep_never_holds);
    RUN_TEST(test_edge_hold_flip_over_top_holds_until_flip_back);
    RUN_TEST(test_edge_hold_flip_under_bottom);
    RUN_TEST(test_edge_hold_flip_spread_over_frames);
    RUN_TEST(test_edge_hold_released_near_centre);
    RUN_TEST(test_edge_hold_reset_drops_hold);
    RUN_TEST(test_edge_hold_diag_trace);
    RUN_TEST(test_processor_edge_hold_keeps_yaw_at_edge);
    RUN_TEST(test_processor_edge_hold_off_follows_flip);
    RUN_TEST(test_processor_edge_hold_dropped_on_sbus_loss);
    return UNITY_END();
}
