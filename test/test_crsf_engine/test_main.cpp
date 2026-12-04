// RX->FC engine tests: cut-through equivalence, CRC safety, stream robustness.
#include <string.h>
#include <unity.h>

#include <vector>

#include "bridge/crsf_engine.h"
#include "bridge/frame_observer.h"
#include "proto/crc8.h"
#include "proto/crsf.h"

using namespace htb;
using Bytes = std::vector<uint8_t>;

static uint32_t rng_state = 0xC0FFEE11u;
static uint32_t rnd() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

void setUp() {}
void tearDown() {}

static Bytes run(RcPatchEngine& e, const Bytes& in, std::vector<RcPatchEngine::Result>* res = nullptr) {
    Bytes out;
    uint8_t buf[RcPatchEngine::kMaxOut];
    for (uint8_t b : in) {
        auto r = e.feed(b, buf);
        out.insert(out.end(), buf, buf + r.n_out);
        if (res) res->push_back(r);
    }
    return out;
}

static Bytes runMode(EngineMode m, const crsf::PatchTable* t, const Bytes& in) {
    RcPatchEngine e;
    e.setMode(m);
    e.setPatchSource(t);
    Bytes out = run(e, in);
    uint8_t buf[RcPatchEngine::kMaxOut];
    int n = e.abort(buf);  // flush anything held at end of stream
    out.insert(out.end(), buf, buf + n);
    return out;
}

static Bytes rcFrame(const uint16_t ch[16], uint8_t addr = 0xC8) {
    uint8_t f[crsf::RC_FRAME_LEN];
    crsf::buildRcFrame(addr, ch, f);
    return Bytes(f, f + crsf::RC_FRAME_LEN);
}

static Bytes genericFrame(uint8_t addr, uint8_t type, const Bytes& payload) {
    Bytes f{addr, (uint8_t)(payload.size() + 2), type};
    f.insert(f.end(), payload.begin(), payload.end());
    f.push_back(crc8_d5(f.data() + 2, payload.size() + 1));
    return f;
}

struct Target {
    int ch;
    uint16_t val;
};

static void makePatch(crsf::PatchTable& t, const std::vector<Target>& tg) {
    crsf::patchClear(t);
    for (auto& x : tg) crsf::patchSetChannel(t, x.ch, x.val);
}

static std::vector<Target> randomTargets() {
    std::vector<Target> tg;
    int n = 1 + rnd() % 3;
    bool used[16] = {false};
    while ((int)tg.size() < n) {
        int c = rnd() % 16;
        if (used[c]) continue;
        used[c] = true;
        tg.push_back({c, (uint16_t)(rnd() & 0x7FF)});
    }
    return tg;
}

// Reference: decode -> modify -> encode -> CRC.
static Bytes reference(const uint16_t ch[16], const std::vector<Target>& tg, uint8_t addr) {
    uint16_t m[16];
    memcpy(m, ch, sizeof(m));
    for (auto& x : tg) m[x.ch] = x.val;
    return rcFrame(m, addr);
}

// ---------------------------------------------------------------------------
static void test_cut_through_equivalence_property() {
    for (int it = 0; it < 5000; it++) {
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        auto tg = randomTargets();
        crsf::PatchTable t;
        makePatch(t, tg);
        const uint8_t addrs[] = {0xC8, 0xEA, 0xEC, 0xEE};
        uint8_t addr = addrs[rnd() % 4];
        Bytes in = rcFrame(ch, addr);
        Bytes exp = reference(ch, tg, addr);
        Bytes ct = runMode(EngineMode::CutThrough, &t, in);
        Bytes sf = runMode(EngineMode::StoreForward, &t, in);
        TEST_ASSERT_EQUAL_UINT32(exp.size(), ct.size());
        TEST_ASSERT_EQUAL_HEX8_ARRAY(exp.data(), ct.data(), exp.size());
        TEST_ASSERT_EQUAL_HEX8_ARRAY(exp.data(), sf.data(), exp.size());
    }
}

static void test_invalid_input_crc_gives_invalid_output_crc() {
    for (int it = 0; it < 3000; it++) {
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        auto tg = randomTargets();
        crsf::PatchTable t;
        makePatch(t, tg);
        Bytes in = rcFrame(ch);
        // Corrupt either a payload bit or the CRC byte.
        if (rnd() & 1)
            in[3 + rnd() % 22] ^= (uint8_t)(1u << (rnd() % 8));
        else
            in[25] ^= (uint8_t)(1 + rnd() % 255);
        TEST_ASSERT_NOT_EQUAL(crc8_d5(in.data() + 2, 23), in[25]);  // really invalid

        for (EngineMode m : {EngineMode::CutThrough, EngineMode::StoreForward}) {
            Bytes out = runMode(m, &t, in);
            TEST_ASSERT_EQUAL_UINT32(in.size(), out.size());
            TEST_ASSERT_NOT_EQUAL_MESSAGE(crc8_d5(out.data() + 2, 23), out[25],
                                          "corrupted frame was repaired");
        }
        // Store-and-forward forwards the bad frame untouched.
        Bytes sf = runMode(EngineMode::StoreForward, &t, in);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(in.data(), sf.data(), in.size());
    }
}

static void test_empty_patch_is_transparent() {
    crsf::PatchTable t;
    crsf::patchClear(t);
    for (int it = 0; it < 500; it++) {
        Bytes in;
        for (int i = 0; i < 300; i++) in.push_back((uint8_t)rnd());
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        Bytes f = rcFrame(ch);
        if (it & 1) f[25] ^= 0x55;  // invalid frames too
        in.insert(in.begin() + rnd() % in.size(), f.begin(), f.end());
        TEST_ASSERT_TRUE(runMode(EngineMode::CutThrough, &t, in) == in);
        TEST_ASSERT_TRUE(runMode(EngineMode::StoreForward, &t, in) == in);
        TEST_ASSERT_TRUE(runMode(EngineMode::CutThrough, nullptr, in) == in);
    }
}

static void test_non_rc_frames_forwarded_identically() {
    crsf::PatchTable t;
    makePatch(t, {{6, 1234}, {7, 200}});
    Bytes in;
    // Link statistics, device info, MSP, extended frames, subset RC (0x17),
    // RC-type with wrong length - all must pass unchanged.
    Bytes ls = genericFrame(0xC8, 0x14, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10});
    Bytes di = genericFrame(0xC8, 0x29, {0xEA, 0xEE, 'E', 'L', 'R', 'S', 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11});
    Bytes msp = genericFrame(0xC8, 0x7B, {0xC8, 0xEC, 0x30, 1, 2, 3, 4, 5, 6});
    Bytes sub = genericFrame(0xC8, 0x17, Bytes(20, 0x5A));
    Bytes wronglen = genericFrame(0xC8, 0x16, Bytes(21, 0xA5));
    for (auto* f : {&ls, &di, &msp, &sub, &wronglen}) in.insert(in.end(), f->begin(), f->end());
    for (EngineMode m : {EngineMode::CutThrough, EngineMode::StoreForward})
        TEST_ASSERT_TRUE(runMode(m, &t, in) == in);
}

static void test_stream_robustness_garbage_partial_false_headers_back_to_back() {
    for (int it = 0; it < 1500; it++) {
        auto tg = randomTargets();
        crsf::PatchTable t;
        makePatch(t, tg);

        Bytes in, expect_ct;
        std::vector<std::pair<size_t, size_t>> rc_spans;  // spans of valid RC frames in `in`
        int pieces = 3 + rnd() % 8;
        for (int p = 0; p < pieces; p++) {
            int kind = rnd() % 6;
            if (kind == 0) {  // valid RC frame
                uint16_t ch[16];
                for (auto& v : ch) v = rnd() & 0x7FF;
                Bytes f = rcFrame(ch);
                rc_spans.push_back({in.size(), f.size()});
                in.insert(in.end(), f.begin(), f.end());
            } else if (kind == 1) {  // non-RC frame
                Bytes pl;
                int n = rnd() % 20;
                for (int i = 0; i < n; i++) pl.push_back((uint8_t)rnd());
                Bytes f = genericFrame(0xC8, 0x14, pl);
                in.insert(in.end(), f.begin(), f.end());
            } else if (kind == 2) {  // partial RC frame (truncated)
                uint16_t ch[16];
                for (auto& v : ch) v = rnd() & 0x7FF;
                Bytes f = rcFrame(ch);
                in.insert(in.end(), f.begin(), f.begin() + 1 + rnd() % 24);
                // Followed by a valid frame start would be misaligned; add garbage
            } else if (kind == 3) {  // false header bytes (sync + bad len)
                in.push_back(0xC8);
                in.push_back((uint8_t)(63 + rnd() % 100));
            } else {  // random garbage without sync bytes
                int n = 1 + rnd() % 10;
                for (int i = 0; i < n; i++) {
                    uint8_t b = (uint8_t)rnd();
                    if (crsf::isSyncByte(b)) b = 0x00;
                    in.push_back(b);
                }
            }
        }

        for (EngineMode m : {EngineMode::CutThrough, EngineMode::StoreForward}) {
            Bytes out = runMode(m, &t, in);
            // Never originates or drops bytes.
            TEST_ASSERT_EQUAL_UINT32(in.size(), out.size());
            // Bytes outside RC frames that the engine patched must be in a
            // frame whose output CRC is invalid. Concretely: every 26-byte
            // window in the output that differs from the input must not be a
            // valid RC frame unless it matches the reference patch.
            for (size_t i = 0; i < out.size(); i++) {
                if (out[i] == in[i]) continue;
                // A changed byte: find the RC-header candidate it belongs to.
                bool explained = false;
                for (size_t s = (i >= 25 ? i - 25 : 0); s <= i; s++) {
                    if (s + 2 < in.size() && crsf::isSyncByte(in[s]) && in[s + 1] == 0x18 && in[s + 2] == 0x16) {
                        if (s + 26 <= out.size()) {
                            bool in_valid = crc8_d5(in.data() + s + 2, 23) == in[s + 25];
                            bool out_valid = crc8_d5(out.data() + s + 2, 23) == out[s + 25];
                            if (!in_valid) TEST_ASSERT_FALSE_MESSAGE(out_valid, "invalid input became valid");
                        }
                        explained = true;
                        break;
                    }
                }
                TEST_ASSERT_TRUE_MESSAGE(explained, "byte changed outside any RC frame candidate");
            }
            // Valid RC frames that start the stream or follow a clean boundary
            // must be patched exactly like the reference.
            for (auto& sp : rc_spans) {
                if (sp.first != 0) continue;
                uint16_t ch[16];
                crsf::unpackChannels(in.data() + 3, ch);
                Bytes exp = reference(ch, tg, in[0]);
                TEST_ASSERT_EQUAL_HEX8_ARRAY(exp.data(), out.data(), 26);
            }
        }
    }
}

static void test_back_to_back_rc_frames_all_patched() {
    crsf::PatchTable t;
    std::vector<Target> tg = {{5, 1500}, {11, 300}, {15, 2000}};
    makePatch(t, tg);
    Bytes in, exp;
    for (int k = 0; k < 50; k++) {
        uint16_t ch[16];
        for (auto& v : ch) v = rnd() & 0x7FF;
        Bytes f = rcFrame(ch);
        Bytes r = reference(ch, tg, 0xC8);
        in.insert(in.end(), f.begin(), f.end());
        exp.insert(exp.end(), r.begin(), r.end());
    }
    for (EngineMode m : {EngineMode::CutThrough, EngineMode::StoreForward})
        TEST_ASSERT_TRUE(runMode(m, &t, in) == exp);
}

static void test_cut_through_snapshot_fixed_within_frame() {
    // Changing the patch source mid-frame must not affect the current frame.
    crsf::PatchTable a, b;
    makePatch(a, {{7, 100}});
    makePatch(b, {{7, 1900}});
    uint16_t ch[16];
    for (auto& v : ch) v = 992;
    Bytes in = rcFrame(ch);
    RcPatchEngine e;
    e.setMode(EngineMode::CutThrough);
    e.setPatchSource(&a);
    Bytes out;
    uint8_t buf[RcPatchEngine::kMaxOut];
    for (size_t i = 0; i < in.size(); i++) {
        if (i == 10) e.setPatchSource(&b);
        auto r = e.feed(in[i], buf);
        out.insert(out.end(), buf, buf + r.n_out);
    }
    Bytes exp = reference(ch, {{7, 100}}, 0xC8);
    TEST_ASSERT_TRUE(out == exp);
}

static void test_cut_through_one_byte_out_per_byte_in() {
    crsf::PatchTable t;
    makePatch(t, {{4, 777}});
    RcPatchEngine e;
    e.setPatchSource(&t);
    uint8_t buf[RcPatchEngine::kMaxOut];
    for (int i = 0; i < 20000; i++) {
        auto r = e.feed((uint8_t)rnd(), buf);
        TEST_ASSERT_EQUAL_UINT8(1, r.n_out);
    }
}

static void test_results_and_last_frames() {
    crsf::PatchTable t;
    makePatch(t, {{8, 1000}});
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) ch[i] = (uint16_t)(200 + i * 50);
    Bytes in = rcFrame(ch);
    for (EngineMode m : {EngineMode::CutThrough, EngineMode::StoreForward}) {
        RcPatchEngine e;
        e.setMode(m);
        e.setPatchSource(&t);
        std::vector<RcPatchEngine::Result> res;
        run(e, in, &res);
        TEST_ASSERT_TRUE(res[0].frame_started);
        TEST_ASSERT_TRUE(res.back().frame_done);
        TEST_ASSERT_TRUE(res.back().crc_ok);
        TEST_ASSERT_TRUE(res.back().is_rc);
        TEST_ASSERT_TRUE(res.back().rc_patched);
        uint16_t back_in[16], back_out[16];
        crsf::unpackChannels(e.lastRcIn(), back_in);
        crsf::unpackChannels(e.lastRcOut(), back_out);
        TEST_ASSERT_EQUAL_UINT16_ARRAY(ch, back_in, 16);
        TEST_ASSERT_EQUAL_UINT16(1000, back_out[8]);
        TEST_ASSERT_EQUAL_UINT16(ch[7], back_out[7]);
        TEST_ASSERT_TRUE(e.idle());
    }
}

static void test_store_forward_abort_flushes_held_bytes() {
    crsf::PatchTable t;
    makePatch(t, {{8, 1000}});
    uint16_t ch[16] = {0};
    Bytes in = rcFrame(ch);
    in.resize(12);  // truncated
    RcPatchEngine e;
    e.setMode(EngineMode::StoreForward);
    e.setPatchSource(&t);
    Bytes out = run(e, in);
    TEST_ASSERT_EQUAL_UINT32(0, out.size());  // held
    TEST_ASSERT_FALSE(e.idle());
    uint8_t buf[RcPatchEngine::kMaxOut];
    int n = e.abort(buf);
    TEST_ASSERT_EQUAL(12, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(in.data(), buf, 12);  // forwarded unmodified
    TEST_ASSERT_TRUE(e.idle());
}

// ---- Frame observer --------------------------------------------------------
static void test_observer_flight_mode_and_counts() {
    const char* fm = "ACRO*";
    Bytes pl((const uint8_t*)fm, (const uint8_t*)fm + 6);  // incl NUL
    Bytes f = genericFrame(0xC8, 0x21, pl);
    char out[16];
    TEST_ASSERT_TRUE(extractFlightMode(f.data(), (int)f.size(), out, sizeof(out)));
    TEST_ASSERT_EQUAL_STRING("ACRO*", out);
    DirStats st{};
    countFrame(st, f.data(), true);
    countFrame(st, f.data(), false);
    TEST_ASSERT_EQUAL_UINT32(1, st.frames_ok);
    TEST_ASSERT_EQUAL_UINT32(1, st.crc_errors);
    TEST_ASSERT_EQUAL_UINT32(1, st.type_counts[trackedTypeIndex(0x21)]);
}

static void test_observer_baud_negotiation() {
    // RX -> FC proposal: dest C8, orig EC, 0A 70, port 0, baud 921600 BE, cmd crc
    Bytes pl = {0xC8, 0xEC, 0x0A, 0x70, 0x00, 0x00, 0x0E, 0x10, 0x00};
    pl.push_back(crc8_ba(Bytes({0x32, 0xC8, 0xEC, 0x0A, 0x70, 0x00, 0x00, 0x0E, 0x10, 0x00}).data(), 10));
    Bytes f = genericFrame(0xC8, 0x32, pl);
    TEST_ASSERT_EQUAL(14, (int)f.size());
    BaudNegotiation bn;
    TEST_ASSERT_TRUE(observeBaudNegotiation(bn, f.data(), (int)f.size()));
    TEST_ASSERT_EQUAL_UINT32(1, bn.proposals);
    TEST_ASSERT_EQUAL_UINT32(921600, bn.proposed_baud);
    // FC -> RX response, accepted
    Bytes rp = {0xEC, 0xC8, 0x0A, 0x71, 0x00, 0x01, 0x00};
    Bytes r = genericFrame(0xC8, 0x32, rp);
    TEST_ASSERT_TRUE(observeBaudNegotiation(bn, r.data(), (int)r.size()));
    TEST_ASSERT_EQUAL_UINT32(1, bn.responses);
    TEST_ASSERT_TRUE(bn.last_accepted);
    // Bind command is not a speed frame.
    const uint8_t bind[] = {0xC8, 0x07, 0x32, 0xEC, 0xC8, 0x10, 0x01, 0x9E, 0xE8};
    TEST_ASSERT_FALSE(observeBaudNegotiation(bn, bind, sizeof(bind)));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_cut_through_equivalence_property);
    RUN_TEST(test_invalid_input_crc_gives_invalid_output_crc);
    RUN_TEST(test_empty_patch_is_transparent);
    RUN_TEST(test_non_rc_frames_forwarded_identically);
    RUN_TEST(test_stream_robustness_garbage_partial_false_headers_back_to_back);
    RUN_TEST(test_back_to_back_rc_frames_all_patched);
    RUN_TEST(test_cut_through_snapshot_fixed_within_frame);
    RUN_TEST(test_cut_through_one_byte_out_per_byte_in);
    RUN_TEST(test_results_and_last_frames);
    RUN_TEST(test_store_forward_abort_flushes_held_bytes);
    RUN_TEST(test_observer_flight_mode_and_counts);
    RUN_TEST(test_observer_baud_negotiation);
    return UNITY_END();
}
