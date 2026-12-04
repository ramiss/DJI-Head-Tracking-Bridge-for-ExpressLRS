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
    RUN_TEST(test_off_on_arm_on_after_disarm_delay);
    RUN_TEST(test_link_lost_while_armed_stays_off);
    RUN_TEST(test_reboot_mid_flight_does_not_light_ap_before_first_frame);
    RUN_TEST(test_boot_button_force);
    RUN_TEST(test_latency_percentile);
    RUN_TEST(test_spsc_ring);
    return UNITY_END();
}
