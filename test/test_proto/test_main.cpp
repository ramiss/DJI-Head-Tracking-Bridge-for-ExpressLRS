// CRC8, CRSF channel packing and SBUS parser tests.
#include <string.h>
#include <unity.h>

#include "proto/crc8.h"
#include "proto/crsf.h"
#include "proto/sbus.h"

using namespace htb;

static uint32_t rng_state = 0x12345678u;
static uint32_t rnd() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

void setUp() {}
void tearDown() {}

// ---- CRC -------------------------------------------------------------------
static void test_crc8_dvb_s2_check_value() {
    // CRC-8/DVB-S2 catalogue check value for "123456789".
    const char* s = "123456789";
    TEST_ASSERT_EQUAL_HEX8(0xBC, crc8_d5((const uint8_t*)s, 9));
}

static void test_crc8_real_betaflight_bind_frame() {
    // Betaflight rx/crsf.c crsfRxBind(): hard-coded, known-good frame
    // C8 07 32 EC C8 10 01 9E E8
    //   9E = command CRC (poly 0xBA) over 32 EC C8 10 01
    //   E8 = frame CRC (poly 0xD5) over 32 EC C8 10 01 9E
    const uint8_t f[] = {0xC8, 0x07, 0x32, 0xEC, 0xC8, 0x10, 0x01, 0x9E, 0xE8};
    TEST_ASSERT_EQUAL_HEX8(0x9E, crc8_ba(f + 2, 5));
    TEST_ASSERT_EQUAL_HEX8(0xE8, crc8_d5(f + 2, 6));
}

static void test_crc8_incremental_matches_block() {
    uint8_t d[40];
    for (auto& b : d) b = (uint8_t)rnd();
    uint8_t c = 0;
    for (auto b : d) c = crc8_d5_update(c, b);
    TEST_ASSERT_EQUAL_HEX8(crc8_d5(d, sizeof(d)), c);
}

// ---- Channel packing ---------------------------------------------------------
static void test_pack_unpack_roundtrip_random() {
    for (int it = 0; it < 5000; it++) {
        uint16_t ch[16], back[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        uint8_t p[22];
        crsf::packChannels(ch, p);
        crsf::unpackChannels(p, back);
        TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, back, 16);
    }
}

static void test_pack_known_center_frame() {
    // All channels 992 (0x3E0) -> well-known repeating pattern E0 03 1F F8 C0 07 3E F0 81 0F 7C.
    uint16_t ch[16];
    for (auto& v : ch) v = 992;
    uint8_t p[22];
    crsf::packChannels(ch, p);
    const uint8_t expect[11] = {0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, p, 11);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, p + 11, 11);
}

static void test_build_rc_frame_crc_valid() {
    uint16_t ch[16];
    for (auto& v : ch) v = rnd() & 0x7FF;
    uint8_t f[crsf::RC_FRAME_LEN];
    crsf::buildRcFrame(0xC8, ch, f);
    TEST_ASSERT_EQUAL_HEX8(0x18, f[1]);
    TEST_ASSERT_EQUAL_HEX8(0x16, f[2]);
    TEST_ASSERT_EQUAL_HEX8(crc8_d5(f + 2, 23), f[25]);
}

static void test_patch_table_sets_only_target_bits() {
    for (int it = 0; it < 2000; it++) {
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        uint8_t p[22];
        crsf::packChannels(ch, p);
        crsf::PatchTable t;
        crsf::patchClear(t);
        int c = rnd() % 16;
        uint16_t val = rnd() & 0x7FF;
        crsf::patchSetChannel(t, c, val);
        uint8_t q[22];
        for (int i = 0; i < 22; i++) q[i] = (uint8_t)((p[i] & ~t.mask[i]) | t.val[i]);
        uint16_t back[16];
        crsf::unpackChannels(q, back);
        for (int k = 0; k < 16; k++) TEST_ASSERT_EQUAL_UINT16(k == c ? val : ch[k], back[k]);
    }
}

static void test_scaling() {
    TEST_ASSERT_EQUAL_UINT16(992, crsf::usToRaw(1500));
    TEST_ASSERT_EQUAL_UINT16(172, crsf::usToRaw(987.5f));  // 172 <-> 987.5 us by the 5/8 formula
    TEST_ASSERT_EQUAL_UINT16(1811, crsf::usToRaw(2011.875f));
    TEST_ASSERT_EQUAL_UINT16(0, crsf::usToRaw(0));
    TEST_ASSERT_EQUAL_UINT16(2047, crsf::usToRaw(5000));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1500.0f, crsf::rawToUs(992));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 987.5f, crsf::rawToUs(172));
    for (int v = 0; v < 2048; v++) TEST_ASSERT_EQUAL_UINT16(v, crsf::usToRaw(crsf::rawToUs(v)));
}

// ---- SBUS --------------------------------------------------------------------
static void makeSbus(uint8_t* f, const uint16_t ch[16], uint8_t flags, uint8_t footer) {
    f[0] = 0x0F;
    crsf::packChannels(ch, f + 1);
    f[23] = flags;
    f[24] = footer;
}

static int feedAll(SbusParser& p, const uint8_t* d, int n) {
    int frames = 0;
    for (int i = 0; i < n; i++)
        if (p.feed(d[i], false)) frames++;
    return frames;
}

static void test_sbus_basic_and_flags() {
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) ch[i] = (uint16_t)(100 * i + 7);
    uint8_t f[25];
    makeSbus(f, ch, sbus::FLAG_FRAME_LOST | sbus::FLAG_CH17, 0x00);
    SbusParser p;
    TEST_ASSERT_EQUAL(1, feedAll(p, f, 25));
    TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, p.frame().ch, 16);
    TEST_ASSERT_EQUAL_HEX8(sbus::FLAG_FRAME_LOST | sbus::FLAG_CH17, p.frame().flags);

    makeSbus(f, ch, sbus::FLAG_FAILSAFE, 0x00);
    TEST_ASSERT_EQUAL(1, feedAll(p, f, 25));
    TEST_ASSERT_TRUE(p.frame().flags & sbus::FLAG_FAILSAFE);
}

static void test_sbus_footer_variants() {
    uint16_t ch[16] = {0};
    uint8_t f[25];
    const uint8_t good[] = {0x00, 0x04, 0x14, 0x24, 0x34};
    for (uint8_t ft : good) {
        SbusParser p;
        makeSbus(f, ch, 0, ft);
        TEST_ASSERT_EQUAL_MESSAGE(1, feedAll(p, f, 25), "valid footer rejected");
    }
    const uint8_t bad[] = {0x01, 0x0F, 0xFF, 0x08, 0x40};
    for (uint8_t ft : bad) {
        SbusParser p;
        makeSbus(f, ch, 0, ft);
        TEST_ASSERT_EQUAL_MESSAGE(0, feedAll(p, f, 25), "invalid footer accepted");
    }
}

static void test_sbus_resync_after_corruption() {
    SbusParser p;
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) ch[i] = 0x0F0F & 0x7FF;  // data full of 0x0F-ish bytes
    uint8_t f[25];
    makeSbus(f, ch, 0, 0x00);
    // Garbage including false headers, then a truncated frame, then good frames.
    uint8_t junk[] = {0x0F, 0x22, 0x0F, 0x0F, 0x99, 0x0F, 0x00, 0x0F};
    feedAll(p, junk, sizeof(junk));
    feedAll(p, f, 13);
    int got = 0;
    for (int k = 0; k < 6; k++) got += feedAll(p, f, 25);
    TEST_ASSERT_GREATER_OR_EQUAL(4, got);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, p.frame().ch, 16);
}

static void test_sbus_gap_discards_partial() {
    SbusParser p;
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) ch[i] = (uint16_t)(rnd() & 0x7FF);
    uint8_t f[25];
    makeSbus(f, ch, 0, 0x00);
    feedAll(p, f, 10);  // partial
    int got = 0;
    for (int i = 0; i < 25; i++) got += p.feed(f[i], i == 0) ? 1 : 0;  // gap before new frame
    TEST_ASSERT_EQUAL(1, got);
    TEST_ASSERT_EQUAL(1u, p.gap_discards);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, p.frame().ch, 16);
}

static void test_sbus_random_stream_never_false_positive_on_valid_sequence() {
    // Stream of random valid frames back to back must decode every frame.
    SbusParser p;
    int frames = 0;
    for (int k = 0; k < 500; k++) {
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        uint8_t f[25];
        makeSbus(f, ch, (uint8_t)(rnd() & 0x0F), 0x00);
        int got = feedAll(p, f, 25);
        frames += got;
        if (got) TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, p.frame().ch, 16);
    }
    TEST_ASSERT_EQUAL(500, frames);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_crc8_dvb_s2_check_value);
    RUN_TEST(test_crc8_real_betaflight_bind_frame);
    RUN_TEST(test_crc8_incremental_matches_block);
    RUN_TEST(test_pack_unpack_roundtrip_random);
    RUN_TEST(test_pack_known_center_frame);
    RUN_TEST(test_build_rc_frame_crc_valid);
    RUN_TEST(test_patch_table_sets_only_target_bits);
    RUN_TEST(test_scaling);
    RUN_TEST(test_sbus_basic_and_flags);
    RUN_TEST(test_sbus_footer_variants);
    RUN_TEST(test_sbus_resync_after_corruption);
    RUN_TEST(test_sbus_gap_discards_partial);
    RUN_TEST(test_sbus_random_stream_never_false_positive_on_valid_sequence);
    return UNITY_END();
}
