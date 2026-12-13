// Config model: defaults, JSON round-trip, migration and every guard.
#include <string.h>
#include <unity.h>

#include <string>

#include "config/config_model.h"

using namespace htb;

void setUp() {}
void tearDown() {}

static std::string dump(const Config& c) {
    JsonDocument d;
    toJson(c, d.to<JsonObject>());
    std::string s;
    serializeJson(d, s);
    return s;
}

static Config withTargets(uint8_t p, uint8_t y, uint8_t r) {
    Config c = defaultConfig();
    c.axis[AXIS_PITCH].target_crsf_ch = p;
    c.axis[AXIS_YAW].target_crsf_ch = y;
    c.axis[AXIS_ROLL].target_crsf_ch = r;
    return c;
}

static void test_defaults_valid_and_as_specified() {
    Config c = defaultConfig();
    ValidationResult v = validate(c);
    if (!v.ok()) TEST_FAIL_MESSAGE(v.errors[0].msg);
    TEST_ASSERT_EQUAL_UINT32(420000, c.crsf_baud);
    TEST_ASSERT_TRUE(c.bridge_mode == BridgeMode::CutThrough);
    TEST_ASSERT_EQUAL(14, c.axis[AXIS_PITCH].source_sbus_ch);
    TEST_ASSERT_EQUAL(15, c.axis[AXIS_YAW].source_sbus_ch);
    TEST_ASSERT_EQUAL(16, c.axis[AXIS_ROLL].source_sbus_ch);
    for (int i = 0; i < 3; i++) TEST_ASSERT_EQUAL(0, c.axis[i].target_crsf_ch);
    TEST_ASSERT_EQUAL(5, c.sw_arm.ch);
    TEST_ASSERT_EQUAL(1525, c.sw_arm.min_us);
    TEST_ASSERT_EQUAL(2100, c.sw_arm.max_us);
    TEST_ASSERT_EQUAL(1700, c.sw_recenter.min_us);
    for (int i = 0; i < kNumAxes; i++) TEST_ASSERT_EQUAL(0, c.lock_offset[i]);
    TEST_ASSERT_EQUAL(300, c.ramp_ms);
    for (int i = 0; i < kNumAxes; i++) TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.4f, c.axis[i].gain);
    TEST_ASSERT_EQUAL(100, c.sbus_timeout_ms);
    TEST_ASSERT_EQUAL(500, c.sbus_hold_ms);
    TEST_ASSERT_TRUE(c.pitch_freeze);
    TEST_ASSERT_EQUAL_STRING("htbridge", c.wifi.password);
    TEST_ASSERT_EQUAL(2000, c.wifi.on_delay_ms);
    TEST_ASSERT_FALSE(c.wifi.idle_off);  // must stay off by default (BOOT not reachable in the airframe)
    TEST_ASSERT_EQUAL(300, c.wifi.idle_off_s);
    TEST_ASSERT_FALSE(c.wifi.stay_on_armed);  // spec: Wi-Fi off when armed
    TEST_ASSERT_TRUE(c.ht_enabled);
}

static void test_json_roundtrip() {
    Config c = withTargets(6, 7, 8);
    c.crsf_baud = 921600;
    c.bridge_mode = BridgeMode::StoreForward;
    c.sbus_fast = true;
    c.wifi.idle_off = true;
    c.wifi.idle_off_s = 600;
    c.wifi.stay_on_armed = true;
    c.pitch_freeze = false;
    c.axis[AXIS_YAW].reverse = true;
    c.axis[AXIS_YAW].deadband = 0.05f;
    c.axis[AXIS_YAW].expo = 0.3f;
    c.axis[AXIS_YAW].gain = 1.5f;
    c.axis[AXIS_YAW].park_offset = -120;
    c.sw_recenter = {9, 900, 1800};
    c.sw_disable = {10, 1600, 2100};
    c.lock_offset[AXIS_PITCH] = -30;
    c.lock_offset[AXIS_ROLL] = 25;
    c.arm_use_fm_hint = true;
    strcpy(c.wifi.ssid, "MyBridge");
    c.wifi.tx_power_dbm = 11.0f;
    std::string s = dump(c);

    Config back;
    ValidationResult errs;
    TEST_ASSERT_TRUE_MESSAGE(configFromJsonText(s.c_str(), s.size(), back, errs),
                             errs.count ? errs.errors[0].msg : "?");
    TEST_ASSERT_EQUAL_STRING(s.c_str(), dump(back).c_str());
    TEST_ASSERT_TRUE(configEquals(c, back));
    back.axis[AXIS_ROLL].gain = 2.0f;
    TEST_ASSERT_FALSE(configEquals(c, back));
}

static void test_migrate_v1_switch_threshold_to_range() {
    const char* v1 = R"({"schema":1,"switches":{"arm":{"ch":5,"threshold":1500,"invert":false},)"
                     R"("recenter":{"ch":9,"threshold":1700,"invert":true},"disable":{"ch":0}}})";
    Config c;
    ValidationResult e;
    TEST_ASSERT_TRUE_MESSAGE(configFromJsonText(v1, strlen(v1), c, e), e.count ? e.errors[0].msg : "?");
    TEST_ASSERT_EQUAL(1501, c.sw_arm.min_us);  // "> 1500"
    TEST_ASSERT_EQUAL(2100, c.sw_arm.max_us);
    TEST_ASSERT_EQUAL(900, c.sw_recenter.min_us);  // inverted: "<= 1700"
    TEST_ASSERT_EQUAL(1700, c.sw_recenter.max_us);
    TEST_ASSERT_EQUAL(1700, c.sw_disable.min_us);  // no threshold: default range kept
}

static void test_switch_range_and_lock_offset_validation() {
    Config c = defaultConfig();
    TEST_ASSERT_TRUE(validate(c).ok());
    c.sw_disable = {9, 1500, 1500};  // min must be < max
    TEST_ASSERT_TRUE(validate(c).has("switches.disable.min"));
    c.sw_disable = {9, 850, 1300};
    TEST_ASSERT_TRUE(validate(c).has("switches.disable.min"));
    c.sw_disable = {9, 900, 1300};
    c.sw_recenter = {9, 1700, 2100};  // shared channel is fine
    TEST_ASSERT_TRUE(validate(c).ok());
    c.lock_offset[AXIS_YAW] = 501;
    TEST_ASSERT_TRUE(validate(c).has("switches.disable.offset.yaw"));
}

static void test_partial_merge_keeps_other_fields() {
    Config c = withTargets(6, 7, 8);
    JsonDocument d;
    deserializeJson(d, R"({"ht":{"axes":{"yaw":{"gain":2.5}}},"link":{"bridge_mode":"store_forward"}})");
    ValidationResult e;
    mergeJson(d.as<JsonVariantConst>(), c, e);
    TEST_ASSERT_TRUE(e.ok());
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 2.5f, c.axis[AXIS_YAW].gain);
    TEST_ASSERT_EQUAL(7, c.axis[AXIS_YAW].target_crsf_ch);
    TEST_ASSERT_TRUE(c.bridge_mode == BridgeMode::StoreForward);
}

static void test_merge_type_errors_reported() {
    Config c = defaultConfig();
    JsonDocument d;
    deserializeJson(d, R"({"ht":{"ramp_ms":"fast","axes":{"pitch":{"reverse":3}}},"link":{"bridge_mode":"x"}})");
    ValidationResult e;
    mergeJson(d.as<JsonVariantConst>(), c, e);
    TEST_ASSERT_TRUE(e.has("ht.ramp_ms"));
    TEST_ASSERT_TRUE(e.has("ht.axes.pitch.reverse"));
    TEST_ASSERT_TRUE(e.has("link.bridge_mode"));
    TEST_ASSERT_EQUAL(300, c.ramp_ms);  // unchanged
}

static void test_defaults_on_corruption() {
    Config out = withTargets(6, 7, 8);
    ValidationResult e;
    const char* bad = "{\"ht\": {\"ramp_ms\": 30";
    TEST_ASSERT_FALSE(configFromJsonText(bad, strlen(bad), out, e));
    TEST_ASSERT_EQUAL(6, out.axis[AXIS_PITCH].target_crsf_ch);  // untouched on failure
    ValidationResult e2;
    TEST_ASSERT_FALSE(configFromJsonText("[1,2]", 5, out, e2));
}

static void test_migration() {
    // v0 (no schema field) migrates.
    const char* v0 = R"({"ht":{"ramp_ms":450}})";
    Config c;
    ValidationResult e;
    TEST_ASSERT_TRUE(configFromJsonText(v0, strlen(v0), c, e));
    TEST_ASSERT_EQUAL(450, c.ramp_ms);
    // Future schema rejected.
    const char* v99 = R"({"schema":99})";
    ValidationResult e2;
    TEST_ASSERT_FALSE(configFromJsonText(v99, strlen(v99), c, e2));
    TEST_ASSERT_TRUE(e2.has("schema"));
    JsonDocument d;
    deserializeJson(d, "{}");
    TEST_ASSERT_TRUE(migrate(d));
    TEST_ASSERT_EQUAL(kConfigSchemaVersion, d["schema"].as<int>());
}

// ---- guards ------------------------------------------------------------------
static void test_guard_stick_channels() {
    for (uint8_t ch = 1; ch <= 4; ch++) {
        Config c = withTargets(ch, 0, 0);
        TEST_ASSERT_TRUE(validate(c).has("ht.axes.pitch.target_crsf_ch"));
        c.allow_stick_channels = true;
        TEST_ASSERT_TRUE(validate(c).ok());
    }
}

static void test_guard_arm_channel() {
    Config c = withTargets(0, 5, 0);  // arm = CH5 by default
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.yaw.target_crsf_ch"));
    c.sw_arm.ch = 12;
    TEST_ASSERT_TRUE(validate(c).ok());
}

static void test_guard_switch_channels() {
    Config c = withTargets(0, 0, 9);
    c.sw_recenter.ch = 9;
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.roll.target_crsf_ch"));
    c.sw_recenter.ch = 0;
    c.sw_disable.ch = 9;
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.roll.target_crsf_ch"));
    c.sw_disable.ch = 10;
    TEST_ASSERT_TRUE(validate(c).ok());
}

static void test_guard_duplicates() {
    Config c = withTargets(6, 6, 0);
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.yaw.target_crsf_ch"));
    c = withTargets(6, 7, 6);
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.roll.target_crsf_ch"));
    c = withTargets(0, 0, 0);  // multiple "none" is fine
    TEST_ASSERT_TRUE(validate(c).ok());
}

static void test_guard_out_of_range() {
    Config c = withTargets(17, 0, 0);
    TEST_ASSERT_TRUE(validate(c).has("ht.axes.pitch.target_crsf_ch"));
}

static void test_guards_enforced_on_import_path() {
    // Import of a document that violates a guard must be rejected.
    const char* j = R"({"ht":{"axes":{"pitch":{"target_crsf_ch":2}}}})";
    Config c = defaultConfig();
    ValidationResult e;
    TEST_ASSERT_FALSE(configFromJsonText(j, strlen(j), c, e));
    TEST_ASSERT_TRUE(e.has("ht.axes.pitch.target_crsf_ch"));
}

static void test_field_validation() {
    Config c = defaultConfig();
    c.crsf_baud = 123456;
    c.axis[0].in_min = 1600;  // > center
    c.axis[1].deadband = 0.3f;
    c.axis[2].expo = 1.5f;
    c.axis[2].gain = 0.0f;
    c.axis[0].source_sbus_ch = 0;
    c.ramp_ms = 5;
    c.wifi.password[0] = 'x';
    c.wifi.password[1] = 0;
    c.wifi.channel = 14;
    c.wifi.tx_power_dbm = 12.3f;
    c.wifi.idle_off_s = 29;
    ValidationResult v = validate(c);
    TEST_ASSERT_TRUE(v.has("link.crsf_baud"));
    TEST_ASSERT_TRUE(v.has("ht.axes.pitch.in_min"));
    TEST_ASSERT_TRUE(v.has("ht.axes.yaw.deadband"));
    TEST_ASSERT_TRUE(v.has("ht.axes.roll.expo"));
    TEST_ASSERT_TRUE(v.has("ht.axes.roll.gain"));
    TEST_ASSERT_TRUE(v.has("ht.axes.pitch.source_sbus_ch"));
    TEST_ASSERT_TRUE(v.has("ht.ramp_ms"));
    TEST_ASSERT_TRUE(v.has("wifi.password"));
    TEST_ASSERT_TRUE(v.has("wifi.channel"));
    TEST_ASSERT_TRUE(v.has("wifi.tx_power_dbm"));
    TEST_ASSERT_TRUE(v.has("wifi.idle_off_s"));
    for (size_t i = 0; i < kNumCrsfBauds; i++) {
        Config d = defaultConfig();
        d.crsf_baud = kCrsfBauds[i];
        TEST_ASSERT_TRUE(validate(d).ok());
    }
}

// Regression: ArduinoJson 7 stores const char[N] by pointer. toJson() is called
// on temporaries (cfgmgr::current()), so its strings must be copied.
void test_tojson_copies_strings() {
    Config c = defaultConfig();
    strcpy(c.wifi.ssid, "MyAP");
    strcpy(c.wifi.password, "secret123");
    JsonDocument d;
    toJson(c, d.to<JsonObject>());
    memset(c.wifi.ssid, 0xDC, sizeof(c.wifi.ssid) - 1);  // source changes / goes away
    memset(c.wifi.password, 0xDC, sizeof(c.wifi.password) - 1);
    TEST_ASSERT_EQUAL_STRING("MyAP", d["wifi"]["ssid"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("secret123", d["wifi"]["password"].as<const char*>());
}
int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_defaults_valid_and_as_specified);
    RUN_TEST(test_json_roundtrip);
    RUN_TEST(test_tojson_copies_strings);
    RUN_TEST(test_partial_merge_keeps_other_fields);
    RUN_TEST(test_merge_type_errors_reported);
    RUN_TEST(test_defaults_on_corruption);
    RUN_TEST(test_migration);
    RUN_TEST(test_guard_stick_channels);
    RUN_TEST(test_guard_arm_channel);
    RUN_TEST(test_guard_switch_channels);
    RUN_TEST(test_guard_duplicates);
    RUN_TEST(test_guard_out_of_range);
    RUN_TEST(test_guards_enforced_on_import_path);
    RUN_TEST(test_field_validation);
    RUN_TEST(test_migrate_v1_switch_threshold_to_range);
    RUN_TEST(test_switch_range_and_lock_offset_validation);
    return UNITY_END();
}
