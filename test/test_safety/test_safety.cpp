// Safety logic: boot record / safe mode, stall meter, passthrough watchdog,
// the core-1 runtime config guard, and the invariants core 1 enforces at run
// time (a false positive there would silence the FC for no reason, so the
// invariants are exercised here on long random streams).
#include <math.h>
#include <string.h>
#include <unity.h>

#include "bridge/crsf_engine.h"
#include "bridge/sbus_autobaud.h"
#include "config/config_model.h"
#include "diag/fault.h"
#include "ht/ht_processor.h"
#include "proto/crc8.h"
#include "proto/crsf.h"
#include "proto/sbus.h"

using namespace htb;

void setUp() {}
void tearDown() {}

// Deterministic PRNG (xorshift32).
static uint32_t s_rng = 0x12345678u;
static uint32_t rnd() {
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}

// ---------------------------------------------------------------------------
// Boot record
static BootRecord garbage() {
    BootRecord r;
    memset(&r, 0xA5, sizeof(r));
    return r;
}

void test_boot_garbage_record_power_on() {
    BootRecord r = garbage();
    BootInfo b = bootRecordUpdate(r, HwReset::PowerOn);
    TEST_ASSERT_TRUE(bootRecordValid(r));
    TEST_ASSERT_EQUAL(Reason::PowerOn, b.last);
    TEST_ASSERT_EQUAL_UINT8(0, b.consecutive);
    TEST_ASSERT_FALSE(b.safe_mode);
}

void test_boot_garbage_record_panic_counts_one() {
    BootRecord r = garbage();
    BootInfo b = bootRecordUpdate(r, HwReset::Panic);
    TEST_ASSERT_EQUAL(Reason::Panic, b.last);
    TEST_ASSERT_EQUAL_UINT8(1, b.consecutive);
    TEST_ASSERT_FALSE(b.safe_mode);
}

void test_boot_pending_reason_reported_after_software_reset() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordSetPending(r, Reason::HtInvalid);
    BootInfo b = bootRecordUpdate(r, HwReset::Software);
    TEST_ASSERT_EQUAL(Reason::HtInvalid, b.last);
    TEST_ASSERT_EQUAL_UINT8(1, b.consecutive);
    // The pending reason is consumed.
    b = bootRecordUpdate(r, HwReset::Software);
    TEST_ASSERT_EQUAL(Reason::Unknown, b.last);
}

void test_boot_safe_mode_after_three_fault_restarts() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordSetPending(r, Reason::Core1Stall);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::Software).safe_mode);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::Watchdog).safe_mode);
    bootRecordSetPending(r, Reason::FcTxStall);
    BootInfo b = bootRecordUpdate(r, HwReset::Software);
    TEST_ASSERT_TRUE(b.safe_mode);
    TEST_ASSERT_EQUAL_UINT8(3, b.consecutive);
    // A further fault keeps safe mode.
    TEST_ASSERT_TRUE(bootRecordUpdate(r, HwReset::Panic).safe_mode);
}

void test_boot_deliberate_restart_and_power_cycle_leave_safe_mode() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    for (int i = 0; i < 3; i++) bootRecordUpdate(r, HwReset::Panic);
    bootRecordSetPending(r, Reason::UserReboot);
    BootInfo b = bootRecordUpdate(r, HwReset::Software);
    TEST_ASSERT_FALSE(b.safe_mode);
    TEST_ASSERT_EQUAL_UINT8(0, b.consecutive);

    for (int i = 0; i < 3; i++) bootRecordUpdate(r, HwReset::Panic);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::PowerOn).safe_mode);
}

// A crash or watchdog reset keeps Wi-Fi off (BOOT button only) until a power
// cycle or a deliberate restart; core-1 faults and the healthy-uptime clear do not.
void test_boot_crash_locks_wifi_until_power_or_deliberate_restart() {
    BootRecord r = garbage();
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::PowerOn).wifi_locked);
    bootRecordSetPending(r, Reason::HtInvalid);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::Software).wifi_locked);  // core-1 fault: not Wi-Fi's
    TEST_ASSERT_TRUE(bootRecordUpdate(r, HwReset::Panic).wifi_locked);
    bootRecordClearConsecutive(r);  // 60 s healthy
    bootRecordSetPending(r, Reason::FcTxStall);
    TEST_ASSERT_TRUE(bootRecordUpdate(r, HwReset::Software).wifi_locked);
    TEST_ASSERT_TRUE(bootRecordUpdate(r, HwReset::Brownout).wifi_locked);
    bootRecordSetPending(r, Reason::UserReboot);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::Software).wifi_locked);
    TEST_ASSERT_TRUE(bootRecordUpdate(r, HwReset::Watchdog).wifi_locked);
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::PowerOn).wifi_locked);
}

void test_boot_record_flags_are_sealed() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordUpdate(r, HwReset::Panic);
    r.flags = 0;  // corrupted flags must invalidate the record
    TEST_ASSERT_FALSE(bootRecordValid(r));
}

void test_boot_brownout_and_unknown_do_not_change_count() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordUpdate(r, HwReset::Panic);
    bootRecordUpdate(r, HwReset::Panic);
    BootInfo b = bootRecordUpdate(r, HwReset::Brownout);
    TEST_ASSERT_EQUAL(Reason::Brownout, b.last);
    TEST_ASSERT_EQUAL_UINT8(2, b.consecutive);
    b = bootRecordUpdate(r, HwReset::Software);  // nobody recorded a reason
    TEST_ASSERT_EQUAL(Reason::Unknown, b.last);
    TEST_ASSERT_EQUAL_UINT8(2, b.consecutive);
    b = bootRecordUpdate(r, HwReset::Other);
    TEST_ASSERT_EQUAL_UINT8(2, b.consecutive);
}

void test_boot_healthy_uptime_clears_count() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordUpdate(r, HwReset::Panic);
    bootRecordUpdate(r, HwReset::Panic);
    bootRecordClearConsecutive(r);
    TEST_ASSERT_TRUE(bootRecordValid(r));
    TEST_ASSERT_FALSE(bootRecordUpdate(r, HwReset::Panic).safe_mode);
    TEST_ASSERT_EQUAL_UINT8(1, r.consecutive);
}

void test_boot_corrupted_record_detected() {
    BootRecord r = garbage();
    bootRecordUpdate(r, HwReset::PowerOn);
    bootRecordUpdate(r, HwReset::Panic);
    bootRecordUpdate(r, HwReset::Panic);
    r.consecutive = 200;  // bit rot without a matching check word
    TEST_ASSERT_FALSE(bootRecordValid(r));
    BootInfo b = bootRecordUpdate(r, HwReset::Panic);
    TEST_ASSERT_EQUAL_UINT8(1, b.consecutive);  // re-initialised, then counted
}

void test_reason_classification() {
    TEST_ASSERT_TRUE(isFault(Reason::FcTxOverflow));
    TEST_ASSERT_TRUE(isFault(Reason::ConfigGuard));
    TEST_ASSERT_TRUE(isFault(Reason::Core1Stall));
    TEST_ASSERT_TRUE(isFault(Reason::PtUsbStall));
    TEST_ASSERT_TRUE(isFault(Reason::Panic));
    TEST_ASSERT_TRUE(isFault(Reason::Watchdog));
    TEST_ASSERT_FALSE(isFault(Reason::None));
    TEST_ASSERT_FALSE(isFault(Reason::PowerOn));
    TEST_ASSERT_FALSE(isFault(Reason::UserReboot));
    TEST_ASSERT_FALSE(isFault(Reason::PtIdleTimeout));
    TEST_ASSERT_FALSE(isFault(Reason::Brownout));
    for (int i = 0; i < 64; i++) TEST_ASSERT_NOT_NULL(reasonName((Reason)i));
}

// ---------------------------------------------------------------------------
// Stall meter / passthrough watchdog
void test_stall_meter_counts_and_clamps() {
    StallMeter m(10);
    m.reset(1);
    TEST_ASSERT_EQUAL_UINT32(5, m.update(1, 5));
    TEST_ASSERT_EQUAL_UINT32(15, m.update(1, 1000));  // a frozen observer adds at most 10 ms
    TEST_ASSERT_EQUAL_UINT32(0, m.update(2, 5));       // heartbeat moved
    TEST_ASSERT_EQUAL_UINT32(5, m.update(2, 5));
}

void test_pt_watchdog_usb_stall() {
    PtWatchdog w;
    TEST_ASSERT_EQUAL(Reason::None, w.update(10, 0, 0));  // inactive
    w.start(100);
    uint32_t t = 0;
    Reason r = Reason::None;
    while (r == Reason::None && t < 5000) {
        r = w.update(5, 100, 0);  // USB heartbeat frozen
        t += 5;
    }
    TEST_ASSERT_EQUAL(Reason::PtUsbStall, r);
    TEST_ASSERT_TRUE(t > kPtUsbStallMs && t <= kPtUsbStallMs + 10);
}

void test_pt_watchdog_moving_usb_never_trips() {
    PtWatchdog w;
    w.start(0);
    for (uint32_t i = 1; i < 10000; i++) TEST_ASSERT_EQUAL(Reason::None, w.update(5, i, 1000));
}

void test_pt_watchdog_idle_timeout() {
    PtWatchdog w;
    w.start(0);
    TEST_ASSERT_EQUAL(Reason::None, w.update(5, 1, kPtIdleTimeoutMs));
    TEST_ASSERT_EQUAL(Reason::PtIdleTimeout, w.update(5, 2, kPtIdleTimeoutMs + 1));
    w.stop();
    TEST_ASSERT_EQUAL(Reason::None, w.update(5, 2, kPtIdleTimeoutMs + 1));
}

// ---------------------------------------------------------------------------
// Runtime config guard (core 1) vs. validate() (core 0)
static Config targets(uint8_t p, uint8_t y, uint8_t r) {
    Config c = defaultConfig();
    c.axis[AXIS_PITCH].target_crsf_ch = p;
    c.axis[AXIS_YAW].target_crsf_ch = y;
    c.axis[AXIS_ROLL].target_crsf_ch = r;
    return c;
}

void test_runtime_guard_accepts_valid_configs() {
    TEST_ASSERT_TRUE(runtimeGuardsOk(defaultConfig()));
    TEST_ASSERT_TRUE(runtimeGuardsOk(targets(6, 7, 8)));
    Config c = targets(1, 0, 0);
    c.allow_stick_channels = true;
    TEST_ASSERT_TRUE(validate(c).ok());
    TEST_ASSERT_TRUE(runtimeGuardsOk(c));
}

void test_runtime_guard_rejects_what_validate_rejects() {
    Config bad[8];
    bad[0] = targets(2, 0, 0);  // stick channel
    bad[1] = targets(5, 0, 0);  // arm channel (default CH5)
    bad[2] = targets(6, 6, 0);  // duplicate
    bad[3] = targets(17, 0, 0); // out of range
    bad[4] = targets(9, 0, 0);
    bad[4].sw_recenter.ch = 9;  // recenter switch channel
    bad[5] = targets(10, 0, 0);
    bad[5].sw_disable.ch = 10;  // disable switch channel
    bad[6] = targets(6, 0, 0);
    bad[6].axis[0].gain = NAN;
    bad[7] = targets(6, 0, 0);
    bad[7].axis[0].out_min = 1600;  // min > center
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_FALSE_MESSAGE(validate(bad[i]).ok(), "validate should reject");
        TEST_ASSERT_FALSE_MESSAGE(runtimeGuardsOk(bad[i]), "runtime guard should reject");
    }
}

void test_runtime_guard_never_rejects_a_validated_config() {
    // Random configs: anything validate() accepts, the runtime guard must
    // accept too (otherwise a good config would silence the FC).
    int accepted = 0;
    for (int n = 0; n < 20000; n++) {
        Config c = defaultConfig();
        c.allow_stick_channels = rnd() & 1;
        c.sw_arm.ch = rnd() % 18;
        c.sw_recenter.ch = rnd() % 18;
        c.sw_disable.ch = rnd() % 18;
        for (int i = 0; i < kNumAxes; i++) {
            c.axis[i].target_crsf_ch = rnd() % 18;
            c.axis[i].source_sbus_ch = rnd() % 18;
            c.axis[i].gain = (float)(rnd() % 400) / 100.0f;
        }
        if (validate(c).ok()) {
            accepted++;
            TEST_ASSERT_TRUE(runtimeGuardsOk(c));
        }
    }
    TEST_ASSERT_TRUE(accepted > 100);
}

// ---------------------------------------------------------------------------
// Core-1 invariants
void test_us_to_raw_nan_is_clamped() {
    TEST_ASSERT_EQUAL_UINT16(0, crsf::usToRaw(NAN));
    TEST_ASSERT_EQUAL_UINT16(2047, crsf::usToRaw(INFINITY));
    TEST_ASSERT_EQUAL_UINT16(0, crsf::usToRaw(-INFINITY));
}

// Feed a long stream of valid RC frames, other frames, junk and truncated
// frames. Core 1 faults if (a) cut-through emits != 1 byte per byte, or (b)
// bytes in != bytes out + engine.held(). Neither may ever happen.
static void runPipeInvariant(EngineMode mode) {
    RcPatchEngine eng;
    eng.setMode(mode);
    crsf::PatchTable patch;
    crsf::patchClear(patch);
    crsf::patchSetChannel(patch, 7, 1234);
    crsf::patchSetChannel(patch, 12, 300);
    eng.setPatchSource(&patch);

    uint32_t in = 0, out = 0;
    uint8_t buf[RcPatchEngine::kMaxOut];
    auto feed = [&](uint8_t b) {
        RcPatchEngine::Result r = eng.feed(b, buf);
        in++;
        if (mode == EngineMode::CutThrough) TEST_ASSERT_EQUAL_UINT8(1, r.n_out);
        TEST_ASSERT_TRUE(r.n_out <= RcPatchEngine::kMaxOut);
        out += r.n_out;
        TEST_ASSERT_EQUAL_UINT32(in - out, (uint32_t)eng.held());
    };

    for (int n = 0; n < 20000; n++) {
        uint32_t kind = rnd() % 6;
        if (kind <= 2) {  // valid RC frame
            uint16_t ch[16];
            for (int i = 0; i < 16; i++) ch[i] = rnd() & 0x7FF;
            uint8_t f[crsf::RC_FRAME_LEN];
            size_t len = crsf::buildRcFrame(crsf::ADDR_FLIGHT_CONTROLLER, ch, f);
            if (kind == 2) f[5] ^= 0x10;  // corrupt
            size_t cut = (rnd() % 8 == 0) ? rnd() % len : len;  // sometimes truncated
            for (size_t i = 0; i < cut; i++) feed(f[i]);
            if (cut < len) {
                int k = eng.abort(buf);  // inter-frame gap
                out += (uint32_t)k;
                TEST_ASSERT_EQUAL_UINT32(in - out, (uint32_t)eng.held());
            }
        } else if (kind == 3) {  // link statistics-like frame
            uint8_t f[14] = {0xC8, 12, 0x14};
            for (int i = 3; i < 13; i++) f[i] = (uint8_t)rnd();
            f[13] = crc8_d5(f + 2, 11);
            for (uint8_t b : f) feed(b);
        } else {  // junk, including sync-like bytes
            int k = rnd() % 40;
            for (int i = 0; i < k; i++) feed((uint8_t)rnd());
        }
        if (rnd() % 16 == 0) {
            int k = eng.abort(buf);
            out += (uint32_t)k;
            TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)eng.held());
            TEST_ASSERT_EQUAL_UINT32(in, out);
        }
    }
}

void test_pipe_invariant_cut_through() { runPipeInvariant(EngineMode::CutThrough); }
void test_pipe_invariant_store_forward() { runPipeInvariant(EngineMode::StoreForward); }

// The HT output may never leave [out_min, out_max] for any validated config
// and any SBUS input (core 1 faults if it does).
void test_ht_output_within_limits_for_random_inputs() {
    for (int n = 0; n < 300; n++) {
        Config c = defaultConfig();
        c.ramp_ms = 20 + rnd() % 2000;
        c.sbus_hold_ms = rnd() % 1000;
        for (int i = 0; i < kNumAxes; i++) {
            AxisCfg& a = c.axis[i];
            a.target_crsf_ch = (uint8_t)(6 + i);
            a.reverse = rnd() & 1;
            a.deadband = (float)(rnd() % 21) / 100.0f;
            a.expo = (float)(rnd() % 101) / 100.0f;
            a.gain = 0.1f + (float)(rnd() % 290) / 100.0f;
            a.out_min = (uint16_t)(800 + rnd() % 400);
            a.out_max = (uint16_t)(1800 + rnd() % 400);
            a.out_center = (uint16_t)(a.out_min + 1 + rnd() % (a.out_max - a.out_min - 1));
            a.in_min = (uint16_t)(800 + rnd() % 400);
            a.in_max = (uint16_t)(1800 + rnd() % 400);
            a.in_center = (uint16_t)(a.in_min + 1 + rnd() % (a.in_max - a.in_min - 1));
            a.park_offset = (int16_t)((int)(rnd() % 1001) - 500);
        }
        TEST_ASSERT_TRUE(validate(c).ok());
        HtProcessor ht;
        ht.setConfig(&c);
        uint32_t t = 0;
        for (int k = 0; k < 400; k++) {
            t += 1000 + rnd() % 9000;
            if (rnd() % 5) {
                SbusFrame f{};
                for (int i = 0; i < 16; i++) f.ch[i] = (uint16_t)(rnd() & 0x7FF);
                f.flags = (rnd() % 20 == 0) ? sbus::FLAG_FAILSAFE : 0;
                ht.onSbusFrame(f, t);
            }
            uint16_t rc[16];
            for (int i = 0; i < 16; i++) rc[i] = (uint16_t)(rnd() & 0x7FF);
            ht.onRcFrame(rc);
            if (rnd() % 50 == 0) ht.requestRecenter();
            ht.update(t);
            for (int i = 0; i < kNumAxes; i++) {
                float v = ht.outUs(i);
                TEST_ASSERT_TRUE(v >= (float)c.axis[i].out_min - 1.0f && v <= (float)c.axis[i].out_max + 1.0f);
            }
        }
    }
}


// ---- SBUS speed auto-detection ------------------------------------------------
// Simulated line: every 7 ms either a valid frame (right speed) or 25 garbage
// bytes (wrong speed), or nothing (O4 off). Steps of 1 ms like the bridge loop.
struct SbusSim {
    SbusAutoBaud ab;
    uint32_t now = 1000, act = 0, delivered = 0, switches_seen = 0;
    void run(uint32_t ms, int line_fast /* -1 = silent */) {
        for (uint32_t i = 0; i < ms; i++) {
            now++;
            if (line_fast >= 0 && now % 7 == 0) {
                act += 25;
                if ((int)ab.fast() == line_fast && ab.onFrame(now)) delivered++;
            }
            if (ab.tick(now, act)) switches_seen++;
        }
    }
};

void test_sbus_autobaud_stays_on_right_speed() {
    SbusSim s;
    s.ab.start(false, s.now);
    s.run(2000, 0);
    TEST_ASSERT_FALSE(s.ab.fast());
    TEST_ASSERT_TRUE(s.ab.locked());
    TEST_ASSERT_EQUAL_UINT32(0, s.ab.switches());
    TEST_ASSERT_TRUE(s.delivered > 250);
}

void test_sbus_autobaud_finds_fast_and_confirms_before_use() {
    SbusSim s;
    s.ab.start(false, s.now);
    s.run(SbusAutoBaud::kWindowMs + 5, 1);  // O4 sends fast SBUS
    TEST_ASSERT_TRUE(s.ab.fast());
    TEST_ASSERT_EQUAL_UINT32(1, s.ab.switches());
    TEST_ASSERT_EQUAL_UINT32(0, s.delivered);
    s.run(2000, 1);
    TEST_ASSERT_TRUE(s.ab.locked());
    TEST_ASSERT_EQUAL_UINT32(1, s.ab.switches());  // stays
    // The first kConfirmFrames frames were held back, the rest delivered.
    TEST_ASSERT_TRUE(s.delivered > 250);
}

void test_sbus_autobaud_silent_line_never_switches() {
    SbusSim s;
    s.ab.start(true, s.now);
    s.run(10000, -1);
    TEST_ASSERT_TRUE(s.ab.fast());
    TEST_ASSERT_EQUAL_UINT32(0, s.ab.switches());
}

void test_sbus_autobaud_locked_survives_o4_reboot() {
    SbusSim s;
    s.ab.start(false, s.now);
    s.run(1000, 0);
    s.run(5000, -1);  // O4 off for 5 s: no activity, no switch
    TEST_ASSERT_EQUAL_UINT32(0, s.ab.switches());
    uint32_t d = s.delivered;
    s.run(100, 0);
    TEST_ASSERT_EQUAL_UINT32(0, s.ab.switches());
    TEST_ASSERT_TRUE(s.delivered > d);  // used again at once (still confirmed)
}

void test_sbus_autobaud_follows_speed_change() {
    SbusSim s;
    s.ab.start(false, s.now);
    s.run(1000, 0);
    s.run(2000, 1);  // O4 switched to fast SBUS
    TEST_ASSERT_TRUE(s.ab.fast());
    TEST_ASSERT_TRUE(s.ab.locked());
    TEST_ASSERT_EQUAL_UINT32(1, s.ab.switches());
}

void test_sbus_autobaud_single_lucky_frame_not_used() {
    SbusAutoBaud ab;
    ab.start(false, 0);
    TEST_ASSERT_FALSE(ab.onFrame(10));
    TEST_ASSERT_FALSE(ab.onFrame(500));  // too far apart: not consecutive
    TEST_ASSERT_FALSE(ab.onFrame(900));
    TEST_ASSERT_FALSE(ab.locked());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_boot_garbage_record_power_on);
    RUN_TEST(test_boot_garbage_record_panic_counts_one);
    RUN_TEST(test_boot_pending_reason_reported_after_software_reset);
    RUN_TEST(test_boot_safe_mode_after_three_fault_restarts);
    RUN_TEST(test_boot_deliberate_restart_and_power_cycle_leave_safe_mode);
    RUN_TEST(test_boot_crash_locks_wifi_until_power_or_deliberate_restart);
    RUN_TEST(test_boot_record_flags_are_sealed);
    RUN_TEST(test_sbus_autobaud_stays_on_right_speed);
    RUN_TEST(test_sbus_autobaud_finds_fast_and_confirms_before_use);
    RUN_TEST(test_sbus_autobaud_silent_line_never_switches);
    RUN_TEST(test_sbus_autobaud_locked_survives_o4_reboot);
    RUN_TEST(test_sbus_autobaud_follows_speed_change);
    RUN_TEST(test_sbus_autobaud_single_lucky_frame_not_used);
    RUN_TEST(test_boot_brownout_and_unknown_do_not_change_count);
    RUN_TEST(test_boot_healthy_uptime_clears_count);
    RUN_TEST(test_boot_corrupted_record_detected);
    RUN_TEST(test_reason_classification);
    RUN_TEST(test_stall_meter_counts_and_clamps);
    RUN_TEST(test_pt_watchdog_usb_stall);
    RUN_TEST(test_pt_watchdog_moving_usb_never_trips);
    RUN_TEST(test_pt_watchdog_idle_timeout);
    RUN_TEST(test_runtime_guard_accepts_valid_configs);
    RUN_TEST(test_runtime_guard_rejects_what_validate_rejects);
    RUN_TEST(test_runtime_guard_never_rejects_a_validated_config);
    RUN_TEST(test_us_to_raw_nan_is_clamped);
    RUN_TEST(test_pipe_invariant_cut_through);
    RUN_TEST(test_pipe_invariant_store_forward);
    RUN_TEST(test_ht_output_within_limits_for_random_inputs);
    return UNITY_END();
}
