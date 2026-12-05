// Wi-Fi arm policy, plus latency percentile and SPSC ring helpers.
#include <unity.h>

#include "bridge/spsc_ring.h"
#include "diag/latency_hist.h"
#include "net/wifi_policy.h"

using namespace htb;

void setUp() {}
void tearDown() {}

static WifiPolicy pol;
static uint32_t t;

static bool step(bool link, bool armed, bool btn = false, uint32_t dt = 10) {
    t += dt;
    return pol.update({t, link, armed, btn, 2000});
}

static bool stepFor(uint32_t ms, bool link, bool armed, bool btn = false) {
    bool on = false;
    for (uint32_t i = 0; i < ms; i += 10) on = step(link, armed, btn);
    return on;
}

// Idle timeout: clients connected count, step of 10 ms.
static bool stepIdle(uint32_t ms, bool link, bool armed, uint32_t clients, uint32_t idle_ms, bool btn = false) {
    bool on = false;
    for (uint32_t i = 0; i < ms; i += 10) {
        t += 10;
        WifiPolicy::Inputs in{t, link, armed, btn, 2000};
        in.clients = clients;
        in.idle_off_ms = idle_ms;
        on = pol.update(in);
    }
    return on;
}

// Arming: grace with a client connected, optional stay-on.
static bool stepArm(uint32_t ms, bool armed, uint32_t clients, bool stay, uint32_t idle_ms = 0) {
    bool on = false;
    for (uint32_t i = 0; i < ms; i += 10) {
        t += 10;
        WifiPolicy::Inputs in{t, true, armed, false, 2000};
        in.clients = clients;
        in.idle_off_ms = idle_ms;
        in.arm_grace_ms = 1000;
        in.stay_on_armed = stay;
        on = pol.update(in);
    }
    return on;
}

static void test_arm_without_client_turns_off_immediately() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepArm(2100, false, 0, false));
    TEST_ASSERT_FALSE(stepArm(10, true, 0, false));
    TEST_ASSERT_TRUE(pol.armedLatched());
}

static void test_arm_with_client_grace_then_off() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepArm(2100, false, 1, false));
    TEST_ASSERT_TRUE(stepArm(10, true, 1, false));    // banner time
    TEST_ASSERT_TRUE(pol.armedLatched());             // refusals apply at once
    TEST_ASSERT_TRUE(stepArm(900, true, 1, false));
    TEST_ASSERT_FALSE(stepArm(200, true, 1, false));  // off after 1 s
    TEST_ASSERT_FALSE(stepArm(5000, true, 1, false)); // and stays off
}

static void test_stay_on_armed_keeps_running_ap() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepArm(2100, false, 0, true));
    TEST_ASSERT_TRUE(stepArm(600000, true, 0, true));  // armed 10 min, still on
    TEST_ASSERT_TRUE(pol.armedLatched());
    TEST_ASSERT_TRUE(stepArm(10, false, 0, true));      // disarm: no off-blip during the on-delay
    TEST_ASSERT_TRUE(stepArm(5000, false, 0, true));
}

static void test_stay_on_armed_never_starts_wifi() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_FALSE(stepArm(500, false, 0, true));   // on-delay not over: still off
    TEST_ASSERT_FALSE(stepArm(60000, true, 0, true));  // armed: must not start
    TEST_ASSERT_TRUE(stepArm(2100, false, 0, true));   // disarmed: on after the delay
}

static void test_stay_on_armed_idle_timer_paused_and_restarted() {
    pol = WifiPolicy();
    t = 0;
    stepArm(2100, false, 0, true, 30000);
    TEST_ASSERT_TRUE(stepArm(20000, false, 0, true, 30000));
    TEST_ASSERT_TRUE(stepArm(60000, true, 0, true, 30000));   // armed: no idle turn-off
    TEST_ASSERT_TRUE(stepArm(20000, false, 0, true, 30000));  // timer restarted at disarm
    TEST_ASSERT_FALSE(stepArm(11000, false, 0, true, 30000));
}

static void test_idle_timeout_disabled_stays_on() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepIdle(3600000, false, false, 0, 0));  // an hour, no client, feature off
}

static void test_idle_timeout_turns_off_without_clients() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepIdle(2100, true, false, 0, 300000));    // on after the on-delay
    TEST_ASSERT_TRUE(stepIdle(299000, true, false, 0, 300000));  // still on just before 5 min
    TEST_ASSERT_FALSE(stepIdle(2000, true, false, 0, 300000));   // off
    TEST_ASSERT_TRUE(pol.idleOff());
    TEST_ASSERT_FALSE(stepIdle(600000, true, false, 0, 300000)); // stays off
}

static void test_idle_timeout_client_keeps_it_on_and_restarts_timer() {
    pol = WifiPolicy();
    t = 0;
    stepIdle(2100, true, false, 0, 300000);
    TEST_ASSERT_TRUE(stepIdle(200000, true, false, 0, 300000));
    TEST_ASSERT_TRUE(stepIdle(3600000, true, false, 1, 300000));  // phone connected for an hour
    TEST_ASSERT_TRUE(stepIdle(290000, true, false, 0, 300000));   // left: timer starts again
    TEST_ASSERT_FALSE(stepIdle(20000, true, false, 0, 300000));
}

static void test_idle_off_cleared_by_arm_disarm() {
    pol = WifiPolicy();
    t = 0;
    stepIdle(2100, true, false, 0, 30000);
    TEST_ASSERT_FALSE(stepIdle(31000, true, false, 0, 30000));
    TEST_ASSERT_FALSE(stepIdle(1000, true, true, 0, 30000));      // arm (props off)
    TEST_ASSERT_FALSE(pol.idleOff());
    TEST_ASSERT_TRUE(stepIdle(2100, true, false, 0, 30000));      // disarm: back after on-delay
}

static void test_idle_off_cleared_by_boot_button() {
    pol = WifiPolicy();
    t = 0;
    stepIdle(2100, false, false, 0, 30000);
    TEST_ASSERT_FALSE(stepIdle(31000, false, false, 0, 30000));
    TEST_ASSERT_TRUE(stepIdle(3100, false, false, 0, 30000, true));  // hold BOOT 3 s
}

static void test_bench_never_linked_turns_on_after_delay() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_FALSE(step(false, false));
    TEST_ASSERT_FALSE(stepFor(1900, false, false));
    TEST_ASSERT_TRUE(stepFor(200, false, false));
}

static void test_off_on_arm_on_after_disarm_delay() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_TRUE(stepFor(2500, true, false));
    TEST_ASSERT_FALSE(step(true, true));  // immediately off
    TEST_ASSERT_FALSE(stepFor(5000, true, true));
    TEST_ASSERT_FALSE(stepFor(1900, true, false));
    TEST_ASSERT_TRUE(stepFor(200, true, false));
}

static void test_link_lost_while_armed_stays_off() {
    pol = WifiPolicy();
    t = 0;
    stepFor(2500, true, false);
    step(true, true);
    TEST_ASSERT_FALSE(stepFor(60000, false, false));  // crash / RX unplugged
    TEST_ASSERT_TRUE(pol.armedLatched());
    TEST_ASSERT_FALSE(stepFor(1000, true, false));  // disarm seen, delay running
    TEST_ASSERT_TRUE(stepFor(1100, true, false));
}

static void test_reboot_mid_flight_does_not_light_ap_before_first_frame() {
    pol = WifiPolicy();
    t = 0;
    TEST_ASSERT_FALSE(stepFor(100, false, false));
    TEST_ASSERT_FALSE(step(true, true));
    TEST_ASSERT_FALSE(stepFor(10000, true, true));
}

static void test_boot_button_force() {
    pol = WifiPolicy();
    t = 0;
    step(true, true);
    TEST_ASSERT_FALSE(stepFor(2900, true, true, true));
    TEST_ASSERT_TRUE(stepFor(200, true, true, true));  // >3 s held
    TEST_ASSERT_TRUE(pol.forced());
    TEST_ASSERT_TRUE(stepFor(4 * 60 * 1000, true, true, false));
    TEST_ASSERT_FALSE(stepFor(61 * 1000, true, true, false));  // 5 min elapsed
}

static void test_latency_percentile() {
    uint32_t b[kLatBuckets + 1] = {0};
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, latencyPercentileUs(b, kLatBuckets + 1, 0.99f));
    b[4] = 99;   // 1.0..1.25 us
    b[40] = 1;   // 10..10.25 us
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.25f, latencyPercentileUs(b, kLatBuckets + 1, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.25f, latencyPercentileUs(b, kLatBuckets + 1, 0.98f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.25f, latencyPercentileUs(b, kLatBuckets + 1, 0.995f));
    LatencyHist h;
    h.clear();
    h.add(0);
    h.add(1000000);
    TEST_ASSERT_EQUAL_UINT32(1, h.bucket[0]);
    TEST_ASSERT_EQUAL_UINT32(1, h.bucket[kLatBuckets]);
}

static void test_spsc_ring() {
    SpscRing<16> r;
    uint8_t d[20];
    for (int i = 0; i < 20; i++) d[i] = (uint8_t)i;
    TEST_ASSERT_EQUAL(16, r.pushSome(d, 20));
    TEST_ASSERT_FALSE(r.push(1));
    uint8_t o[20];
    TEST_ASSERT_EQUAL(10, r.popSome(o, 10));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(d, o, 10);
    TEST_ASSERT_EQUAL(10, r.pushSome(d + 16, 4) + 6 + r.pushSome(d, 0));
    TEST_ASSERT_EQUAL(10, r.available());
    TEST_ASSERT_EQUAL(10, r.popSome(o, 20));
    TEST_ASSERT_EQUAL_UINT8(10, o[0]);
    TEST_ASSERT_EQUAL_UINT8(19, o[9]);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_bench_never_linked_turns_on_after_delay);
    RUN_TEST(test_arm_without_client_turns_off_immediately);
    RUN_TEST(test_arm_with_client_grace_then_off);
    RUN_TEST(test_stay_on_armed_keeps_running_ap);
    RUN_TEST(test_stay_on_armed_never_starts_wifi);
    RUN_TEST(test_stay_on_armed_idle_timer_paused_and_restarted);
    RUN_TEST(test_idle_timeout_disabled_stays_on);
    RUN_TEST(test_idle_timeout_turns_off_without_clients);
    RUN_TEST(test_idle_timeout_client_keeps_it_on_and_restarts_timer);
    RUN_TEST(test_idle_off_cleared_by_arm_disarm);
    RUN_TEST(test_idle_off_cleared_by_boot_button);
    RUN_TEST(test_off_on_arm_on_after_disarm_delay);
    RUN_TEST(test_link_lost_while_armed_stays_off);
    RUN_TEST(test_reboot_mid_flight_does_not_light_ap_before_first_frame);
    RUN_TEST(test_boot_button_force);
    RUN_TEST(test_latency_percentile);
    RUN_TEST(test_spsc_ring);
    return UNITY_END();
}
