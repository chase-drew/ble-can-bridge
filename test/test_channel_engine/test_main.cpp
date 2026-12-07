#include <unity.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "channel_engine.h"
#include "profile_seed.h"

// =============================================================================
// channel_engine native unit tests
// =============================================================================
// Expected values are pre-computed ground truth derived from the verified
// equations in docs/nd2-can-channels.md. If an assertion disagrees with the
// implementation, suspect the implementation -- check the doc before "fixing"
// a fixture.
//
// Unity's 64-bit and float assertion macros are config-dependent, so raw and
// physical comparisons go through the local helpers below.
// =============================================================================

void setUp(void) {}
void tearDown(void) {}

// Seeded channel indices / synthetic PIDs
enum {
    IX_RPM = 0, IX_THROTTLE, IX_SPEED, IX_STEERING, IX_BRAKE, IX_BRAKEPOS,
    IX_COOLANT, IX_IAT, IX_WHEEL_FL, IX_WHEEL_FR, IX_WHEEL_RL, IX_WHEEL_RR,
    IX_COUNT
};
#define PID(ix) (CHANNEL_PID_BASE + (uint32_t)(ix))

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------
// Exact float identity (no epsilon): used where a value must be carried
// through unchanged, not merely computed close enough.
static bool bitsEqualF(float a, float b) {
    return memcmp(&a, &b, sizeof(float)) == 0;
}

static void assertRaw(int64_t want, int64_t got, const char* what) {
    if (want != got) {
        char msg[192];
        snprintf(msg, sizeof(msg), "%s: raw got %lld want %lld",
                 what, (long long)got, (long long)want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void assertNear(double want, double got, double eps, const char* what) {
    if (!(fabs(want - got) <= eps)) {
        char msg[192];
        snprintf(msg, sizeof(msg), "%s: got %.6f want %.6f (eps %.6f)",
                 what, got, want, eps);
        TEST_FAIL_MESSAGE(msg);
    }
}

static const ChannelEngine::Out* findPid(const ChannelEngine::Out* out, size_t n,
                                         uint32_t pid) {
    for (size_t i = 0; i < n; i++) {
        if (out[i].pid == pid) return &out[i];
    }
    return 0;
}

// Assert a synthetic frame for `pid` exists with exactly these big-endian bytes,
// and that the unused tail of the 8-byte payload is zeroed.
static void assertOut(const ChannelEngine::Out* out, size_t n, uint32_t pid,
                      const uint8_t* expect, uint8_t expectLen, const char* what) {
    const ChannelEngine::Out* o = findPid(out, n, pid);
    if (!o) {
        char msg[128];
        snprintf(msg, sizeof(msg), "%s: no output for pid 0x%08lX",
                 what, (unsigned long)pid);
        TEST_FAIL_MESSAGE(msg);
        return;
    }
    if (o->dlc != expectLen) {
        char msg[128];
        snprintf(msg, sizeof(msg), "%s: dlc got %u want %u",
                 what, (unsigned)o->dlc, (unsigned)expectLen);
        TEST_FAIL_MESSAGE(msg);
    }
    for (uint8_t i = 0; i < expectLen; i++) {
        if (o->data[i] != expect[i]) {
            char msg[160];
            snprintf(msg, sizeof(msg), "%s: byte %u got %02X want %02X",
                     what, (unsigned)i, o->data[i], expect[i]);
            TEST_FAIL_MESSAGE(msg);
        }
    }
    for (uint8_t i = expectLen; i < 8; i++) {
        TEST_ASSERT_EQUAL_UINT8(0, o->data[i]);
    }
}

// A minimal valid def on id 0x100 for the direct-pipeline tests.
static ChannelDef makeDef(uint8_t startBit, uint8_t bitLength, bool bigEndian,
                          bool isSigned, float scale, float offset,
                          float outMul, uint8_t outBytes, bool outSigned) {
    ChannelDef d;
    memset(&d, 0, sizeof(d));
    snprintf(d.name, sizeof(d.name), "t");
    d.enabled   = true;
    d.sourceId  = 0x100;
    d.startBit  = startBit;
    d.bitLength = bitLength;
    d.bigEndian = bigEndian;
    d.isSigned  = isSigned;
    d.scale     = scale;
    d.offset    = offset;
    d.clampLo   = 0.0f;
    d.clampHi   = 0.0f;
    d.outMul    = outMul;
    d.outBytes  = outBytes;
    d.outSigned = outSigned;
    d.outPid    = CHANNEL_PID_BASE + 100;
    snprintf(d.unit, sizeof(d.unit), "u");
    return d;
}

// -----------------------------------------------------------------------------
// 1-2. RPM: bytesToUInt(raw,0,2)/4
// -----------------------------------------------------------------------------
void test_rpm_idle(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const uint8_t d[8] = { 0x0C, 0x80, 0, 0, 0, 0, 0, 0 };   // 3200 -> 800 rpm
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    const uint8_t exp[2] = { 0x03, 0x20 };
    assertOut(out, n, PID(IX_RPM), exp, 2, "rpm idle");

    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw, phys));
    assertRaw(3200, raw, "rpm idle");
    assertNear(800.0, phys, 0.001, "rpm idle phys");
}

void test_rpm_max(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const uint8_t d[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    // 65535 * 0.25 = 16383.75 -> llround 16384, fits u16
    const uint8_t exp[2] = { 0x40, 0x00 };
    assertOut(out, n, PID(IX_RPM), exp, 2, "rpm max");
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)n);   // RPM + throttle + speed on 0x202
}

// -----------------------------------------------------------------------------
// 3. Throttle: E/2.5 (byte 4) -> x0.4
// -----------------------------------------------------------------------------
void test_throttle(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[4] = 0x6E;                                // 110 -> 44.0 %
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    const uint8_t exp[1] = { 0x2C };
    assertOut(out, n, PID(IX_THROTTLE), exp, 1, "throttle");

    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_THROTTLE, raw, phys));
    assertRaw(110, raw, "throttle");
    assertNear(44.0, phys, 0.001, "throttle phys");
}

// -----------------------------------------------------------------------------
// 4-5. Speed: bytesToInt(raw,2,2)/360, signed, outMul 100
// -----------------------------------------------------------------------------
void test_speed_positive(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[2] = 0x1C; d[3] = 0x20;                   // 7200 -> 20.0 m/s
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    const uint8_t exp[2] = { 0x07, 0xD0 };      // 2000
    assertOut(out, n, PID(IX_SPEED), exp, 2, "speed +");
}

void test_speed_negative_sign_extend(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[2] = 0xF8; d[3] = 0x30;                   // 0xF830 -> -2000 -> -5.5556 m/s
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    const uint8_t exp[2] = { 0xFD, 0xD4 };      // -556
    assertOut(out, n, PID(IX_SPEED), exp, 2, "speed -");

    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_SPEED, raw, phys));
    assertRaw(-2000, raw, "speed -");
    assertNear(-5.5555555, phys, 0.0005, "speed - phys");
}

// -----------------------------------------------------------------------------
// 6. Steering: (16000 - bytesToUInt(raw,0,2)) * 0.1, outMul 10
// -----------------------------------------------------------------------------
static void steeringCase(uint8_t hi, uint8_t lo, const uint8_t* exp, const char* what) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[0] = hi; d[1] = lo;
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x086, d, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)n);
    assertOut(out, n, PID(IX_STEERING), exp, 2, what);
}

void test_steering(void) {
    const uint8_t center[2] = { 0x00, 0x00 };   // 16000 -> 0.0 deg
    const uint8_t right[2]  = { 0x13, 0x44 };   // 11068 -> +493.2 deg -> 4932
    const uint8_t left[2]   = { 0xEC, 0xDC };   // 20900 -> -490.0 deg -> -4900
    steeringCase(0x3E, 0x80, center, "steering center");
    steeringCase(0x2B, 0x3C, right,  "steering right");
    steeringCase(0x51, 0xA4, left,   "steering left");
}

// -----------------------------------------------------------------------------
// 7-8. Brake: bits 28..39 of 0x078 (low nibble of byte 3 ++ byte 4)
// -----------------------------------------------------------------------------
// Brake %    : min(max(x-154,0)/4, 100)   == x*0.25 - 38.5, clamp 0..100
// BrakePos % : min(max(x-156,0)/2.56,100) == x/2.56 - 60.9375, clamp 0..100
static void brakeCase(uint8_t b3, uint8_t b4,
                      uint8_t expBrake, uint8_t expPos,
                      int64_t expRaw, const char* what) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[3] = b3; d[4] = b4;
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x078, d, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)n);   // both brake forms
    assertOut(out, n, PID(IX_BRAKE),    &expBrake, 1, what);
    assertOut(out, n, PID(IX_BRAKEPOS), &expPos,   1, what);

    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_BRAKE, raw, phys));
    assertRaw(expRaw, raw, what);
}

void test_brake_field(void) {
    // hard static pump anchor: raw 400 -> 61.5 % (llround 62) / 95.3125 % (95)
    brakeCase(0x01, 0x90, 0x3E, 0x5F, 400, "brake raw 400");
    // bits 24-27 are a different field: junk there must not leak in
    brakeCase(0xF1, 0x90, 0x3E, 0x5F, 400, "brake nibble isolation");
    // released baseline: raw 152 -> -0.5 % clamps to 0 (not llround -1)
    brakeCase(0x00, 0x98, 0x00, 0x00, 152, "brake baseline");
    // full scale: raw 4095 -> 985.25 % clamps to 100
    brakeCase(0x0F, 0xFF, 0x64, 0x64, 4095, "brake max");
    // BrakePos hits exactly 100.0 at raw 412
    brakeCase(0x01, 0x9C, 0x41, 0x64, 412, "brakepos exact 100");
}

// -----------------------------------------------------------------------------
// 9-10. Temperatures: byte - 40, emitted as s16 (-40 must not wrap)
// -----------------------------------------------------------------------------
void test_coolant(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    uint8_t d[8];

    memset(d, 0, sizeof(d));
    d[0] = 0x49;                                // 73 -> 33 C
    size_t n = e.process(0x420, d, 8, out, ChannelEngine::MAX_CHANNELS);
    const uint8_t warm[2] = { 0x00, 0x21 };
    assertOut(out, n, PID(IX_COOLANT), warm, 2, "coolant 33C");

    memset(d, 0, sizeof(d));                    // 0 -> -40 C
    n = e.process(0x420, d, 8, out, ChannelEngine::MAX_CHANNELS);
    const uint8_t cold[2] = { 0xFF, 0xD8 };
    assertOut(out, n, PID(IX_COOLANT), cold, 2, "coolant -40C");
}

void test_iat(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0, sizeof(d));
    d[4] = 0x49;                                // 73 -> 33 C
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x4FA, d, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)n);
    const uint8_t exp[2] = { 0x00, 0x21 };
    assertOut(out, n, PID(IX_IAT), exp, 2, "iat 33C");
}

// -----------------------------------------------------------------------------
// 11. Wheel speeds: four 16-bit fields in one frame
// -----------------------------------------------------------------------------
void test_wheel_speeds(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    // FL 17200, FR 10000, RL 17300, RR 9900
    const uint8_t d[8] = { 0x43, 0x30, 0x27, 0x10, 0x43, 0x94, 0x26, 0xAC };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x215, d, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(4, (uint32_t)n);

    const uint8_t fl[2] = { 0x07, 0xD0 };       //  20.0000 m/s ->  2000
    const uint8_t fr[2] = { 0x00, 0x00 };       //   0.0000 m/s ->     0
    const uint8_t rl[2] = { 0x07, 0xEC };       //  20.2778 m/s ->  2028
    const uint8_t rr[2] = { 0xFF, 0xE4 };       //  -0.2778 m/s ->   -28
    assertOut(out, n, PID(IX_WHEEL_FL), fl, 2, "wheel FL");
    assertOut(out, n, PID(IX_WHEEL_FR), fr, 2, "wheel FR");
    assertOut(out, n, PID(IX_WHEEL_RL), rl, 2, "wheel RL");
    assertOut(out, n, PID(IX_WHEEL_RR), rr, 2, "wheel RR");
}

// -----------------------------------------------------------------------------
// 12. Multiple channels off one id, emitted in definition order
// -----------------------------------------------------------------------------
void test_multi_channel_order(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const uint8_t d[8] = { 0x0C, 0x80, 0x1C, 0x20, 0x6E, 0, 0, 0 };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)n);
    TEST_ASSERT_EQUAL_UINT32(PID(IX_RPM),      out[0].pid);
    TEST_ASSERT_EQUAL_UINT32(PID(IX_THROTTLE), out[1].pid);
    TEST_ASSERT_EQUAL_UINT32(PID(IX_SPEED),    out[2].pid);

    const uint8_t rpm[2]  = { 0x03, 0x20 };
    const uint8_t thr[1]  = { 0x2C };
    const uint8_t spd[2]  = { 0x07, 0xD0 };
    assertOut(out, n, PID(IX_RPM),      rpm, 2, "multi rpm");
    assertOut(out, n, PID(IX_THROTTLE), thr, 1, "multi throttle");
    assertOut(out, n, PID(IX_SPEED),    spd, 2, "multi speed");
}

// -----------------------------------------------------------------------------
// 13. Short frames: never read bytes the frame did not carry
// -----------------------------------------------------------------------------
void test_dlc_guard(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];

    const uint8_t d3[8] = { 0x0C, 0x80, 0x1C, 0, 0, 0, 0, 0 };
    size_t n = e.process(0x202, d3, 3, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)n);   // RPM only (16 bits fit in 24)
    TEST_ASSERT_EQUAL_UINT32(PID(IX_RPM), out[0].pid);

    uint8_t d4[8];
    memset(d4, 0xFF, sizeof(d4));
    n = e.process(0x078, d4, 4, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)n);   // brake needs 40 bits

    uint8_t d1[8];
    memset(d1, 0, sizeof(d1));
    d1[0] = 0x49;
    n = e.process(0x420, d1, 1, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)n);   // coolant is byte 0 only

    n = e.process(0x420, d1, 0, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)n);
}

// -----------------------------------------------------------------------------
// 14-15. Disabled defs and unmapped ids are silent
// -----------------------------------------------------------------------------
void test_disabled_def(void) {
    ChannelEngine e;
    e.clear();
    ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    d.sourceId = 0x202;
    d.enabled  = false;
    TEST_ASSERT_TRUE(e.addChannel(d));

    const uint8_t data[8] = { 0x0C, 0x80, 0, 0, 0, 0, 0, 0 };
    ChannelEngine::Out out[4];
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x202, data, 8, out, 4));
}

void test_unknown_id(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    uint8_t d[8];
    memset(d, 0xAA, sizeof(d));
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x7FF, d, 8, out,
                                                    ChannelEngine::MAX_CHANNELS));
}

// -----------------------------------------------------------------------------
// 16-17. Output encoding: saturation + big-endian byte order
// -----------------------------------------------------------------------------
void test_output_saturation(void) {
    uint8_t out[8];

    // u8 output, physical 300 -> 255
    ChannelDef u8def = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 1, false);
    TEST_ASSERT_EQUAL_UINT8(1, ChannelEngine::encodeOut(u8def, 300.0, out));
    TEST_ASSERT_EQUAL_UINT8(0xFF, out[0]);
    // ...and the negative side of unsigned
    TEST_ASSERT_EQUAL_UINT8(1, ChannelEngine::encodeOut(u8def, -7.0, out));
    TEST_ASSERT_EQUAL_UINT8(0x00, out[0]);

    // s16 output, +/- 40000 -> +32767 / -32768
    ChannelDef s16def = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, true);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(s16def, 40000.0, out));
    TEST_ASSERT_EQUAL_UINT8(0x7F, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0xFF, out[1]);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(s16def, -40000.0, out));
    TEST_ASSERT_EQUAL_UINT8(0x80, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x00, out[1]);

    // 4-byte round trip, unsigned and signed
    ChannelDef u32def = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 4, false);
    TEST_ASSERT_EQUAL_UINT8(4, ChannelEngine::encodeOut(u32def, 40000.0, out));
    const uint8_t expU32[4] = { 0x00, 0x00, 0x9C, 0x40 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expU32, out, 4);

    ChannelDef s32def = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 4, true);
    TEST_ASSERT_EQUAL_UINT8(4, ChannelEngine::encodeOut(s32def, -40000.0, out));
    const uint8_t expS32[4] = { 0xFF, 0xFF, 0x63, 0xC0 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expS32, out, 4);

    // saturation at the u32 ceiling too
    TEST_ASSERT_EQUAL_UINT8(4, ChannelEngine::encodeOut(u32def, 5.0e9, out));
    const uint8_t expMax[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expMax, out, 4);
}

void test_output_big_endian(void) {
    uint8_t out[8];
    ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(d, 4660.0, out));   // 0x1234
    TEST_ASSERT_EQUAL_UINT8(0x12, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x34, out[1]);
    for (int i = 2; i < 8; i++) TEST_ASSERT_EQUAL_UINT8(0, out[i]);
}

// A hand-edited profile can carry NaN/Inf; encodeOut must stay defined.
void test_output_nonfinite(void) {
    uint8_t out[8];
    ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, true);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(d, NAN, out));
    TEST_ASSERT_EQUAL_UINT8(0x00, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x00, out[1]);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(d, INFINITY, out));
    TEST_ASSERT_EQUAL_UINT8(0x7F, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0xFF, out[1]);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(d, -INFINITY, out));
    TEST_ASSERT_EQUAL_UINT8(0x80, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x00, out[1]);
}

// -----------------------------------------------------------------------------
// Clamp semantics: applied to the physical value, before output scaling
// -----------------------------------------------------------------------------
void test_clamp_semantics(void) {
    ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 1, false);
    d.clampLo = 10.0f;
    d.clampHi = 20.0f;
    assertNear(10.0, ChannelEngine::computePhysical(d, 0),   1e-9, "clamp lo");
    assertNear(20.0, ChannelEngine::computePhysical(d, 999), 1e-9, "clamp hi");
    assertNear(15.0, ChannelEngine::computePhysical(d, 15),  1e-9, "clamp mid");

    // clampLo == clampHi and inverted bounds both mean "no clamp"
    d.clampLo = 0.0f; d.clampHi = 0.0f;
    assertNear(-5.0, ChannelEngine::computePhysical(d, -5), 1e-9, "no clamp equal");
    d.clampLo = 20.0f; d.clampHi = 10.0f;
    assertNear(-5.0, ChannelEngine::computePhysical(d, -5), 1e-9, "no clamp inverted");
}

// -----------------------------------------------------------------------------
// 18. lastValue lifecycle
// -----------------------------------------------------------------------------
void test_last_value_lifecycle(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    int64_t raw = 0;
    float   phys = 0.0f;

    TEST_ASSERT_FALSE(e.lastValue(IX_RPM, raw, phys));       // nothing decoded yet
    TEST_ASSERT_FALSE(e.lastValue(IX_COUNT, raw, phys));     // out of range

    const uint8_t d[8] = { 0x0C, 0x80, 0, 0, 0, 0, 0, 0 };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    e.process(0x202, d, 8, out, ChannelEngine::MAX_CHANNELS);

    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw, phys));
    assertRaw(3200, raw, "lastValue rpm");
    assertNear(800.0, phys, 0.001, "lastValue rpm phys");
    // a channel on another id is still untouched
    TEST_ASSERT_FALSE(e.lastValue(IX_COOLANT, raw, phys));

    // clear() forgets the history
    e.seedMazdaNd2();
    TEST_ASSERT_FALSE(e.lastValue(IX_RPM, raw, phys));
}

// -----------------------------------------------------------------------------
// 19. Seed table sanity
// -----------------------------------------------------------------------------
void test_seed_sanity(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    TEST_ASSERT_EQUAL_UINT32((uint32_t)IX_COUNT, (uint32_t)e.channelCount());

    static const char* names[IX_COUNT] = {
        "RPM", "Throttle", "Speed", "Steering", "Brake", "BrakePos",
        "Coolant", "IAT", "WheelFL", "WheelFR", "WheelRL", "WheelRR"
    };
    for (size_t i = 0; i < IX_COUNT; i++) {
        const ChannelDef* d = e.channel(i);
        TEST_ASSERT_NOT_NULL(d);
        TEST_ASSERT_EQUAL_STRING(names[i], d->name);
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)i, d->outPid);
        TEST_ASSERT_TRUE(d->enabled);
        TEST_ASSERT_TRUE(d->bigEndian);
        TEST_ASSERT_TRUE(ChannelEngine::validDef(*d));
        TEST_ASSERT_TRUE(d->unit[0] != '\0');
        TEST_ASSERT_TRUE(d->outMul != 0.0f);
    }
    for (size_t i = 0; i < IX_COUNT; i++) {
        for (size_t j = i + 1; j < IX_COUNT; j++) {
            TEST_ASSERT_TRUE(e.channel(i)->outPid != e.channel(j)->outPid);
        }
    }
    TEST_ASSERT_NULL(e.channel(IX_COUNT));

    // Re-seeding is idempotent, not cumulative.
    e.seedMazdaNd2();
    TEST_ASSERT_EQUAL_UINT32((uint32_t)IX_COUNT, (uint32_t)e.channelCount());
}

// -----------------------------------------------------------------------------
// Definition validity + table capacity
// -----------------------------------------------------------------------------
void test_def_validity(void) {
    ChannelEngine e;
    e.clear();

    ChannelDef ok = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    TEST_ASSERT_TRUE(ChannelEngine::validDef(ok));

    ChannelDef d = ok; d.bitLength = 0;   TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.bitLength = 33;             TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.startBit = 56; d.bitLength = 16;
                                          TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.outBytes = 0;               TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.outBytes = 5;               TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.bigEndian = false; d.startBit = 4;
                                          TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.bigEndian = false; d.bitLength = 12;
                                          TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
    d = ok; d.bigEndian = false;          TEST_ASSERT_TRUE(ChannelEngine::validDef(d));

    // addChannel rejects invalid defs and never grows on failure
    d = ok; d.bitLength = 33;
    TEST_ASSERT_FALSE(e.addChannel(d));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.channelCount());

    // extractRaw refuses an invalid def outright
    uint8_t data[8];
    memset(data, 0xFF, sizeof(data));
    int64_t raw = 0;
    TEST_ASSERT_FALSE(ChannelEngine::extractRaw(data, 8, d, raw));

    // capacity
    for (size_t i = 0; i < ChannelEngine::MAX_CHANNELS; i++) {
        TEST_ASSERT_TRUE(e.addChannel(ok));
    }
    TEST_ASSERT_FALSE(e.addChannel(ok));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS,
                             (uint32_t)e.channelCount());

    // maxOut caps how many synthetic frames one call emits
    ChannelEngine::Out out[4];
    TEST_ASSERT_EQUAL_UINT32(4, (uint32_t)e.process(0x100, data, 8, out, 4));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x100, data, 8, out, 0));
}

// Long names/units from an imported profile must stay NUL-terminated.
void test_name_truncation(void) {
    ChannelEngine e;
    e.clear();
    ChannelDef d = makeDef(0, 8, true, false, 1.0f, 0.0f, 1.0f, 1, false);
    memset(d.name, 'A', sizeof(d.name));
    memset(d.unit, 'B', sizeof(d.unit));
    TEST_ASSERT_TRUE(e.addChannel(d));
    TEST_ASSERT_EQUAL_UINT32(sizeof(d.name) - 1, (uint32_t)strlen(e.channel(0)->name));
    TEST_ASSERT_EQUAL_UINT32(sizeof(d.unit) - 1, (uint32_t)strlen(e.channel(0)->unit));
}

// -----------------------------------------------------------------------------
// 20. Bit extraction vs an independent reference implementation
// -----------------------------------------------------------------------------
// Deliberately naive: expand the payload into a 64-entry bit array (bit 0 =
// MSB of byte 0, per RaceChrono) and accumulate the field MSB-first.
static int64_t refExtractBE(const uint8_t* data, uint8_t startBit, uint8_t len,
                            bool isSigned) {
    uint8_t bits[64];
    for (int i = 0; i < 64; i++) {
        bits[i] = (data[i / 8] & (0x80u >> (i % 8))) ? 1 : 0;
    }
    uint64_t v = 0;
    for (uint8_t k = 0; k < len; k++) {
        v = v * 2 + bits[startBit + k];
    }
    int64_t s = (int64_t)v;
    if (isSigned && bits[startBit]) {           // field MSB set -> negative
        s = (int64_t)v - ((int64_t)1 << len);
    }
    return s;
}

// Byte-aligned little-endian reference: positional weights, low byte first.
static int64_t refExtractLE(const uint8_t* data, uint8_t startBit, uint8_t len,
                            bool isSigned) {
    uint8_t first = startBit / 8;
    uint8_t count = len / 8;
    uint64_t v = 0, mult = 1;
    for (uint8_t k = 0; k < count; k++) {
        v += (uint64_t)data[first + k] * mult;
        mult *= 256;
    }
    int64_t s = (int64_t)v;
    if (isSigned && ((v >> (len - 1)) & 1ULL)) {
        s = (int64_t)v - ((int64_t)1 << len);
    }
    return s;
}

static uint32_t rngState = 0;
static uint32_t xorshift32(void) {
    uint32_t x = rngState;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rngState = x;
    return x;
}

void test_extract_fuzz_big_endian(void) {
    rngState = 0x00C0FFEEu;
    for (int iter = 0; iter < 20000; iter++) {
        uint8_t d[8];
        for (int i = 0; i < 8; i++) d[i] = (uint8_t)(xorshift32() & 0xFF);

        uint8_t startBit = (uint8_t)(xorshift32() % 64);
        uint8_t room     = (uint8_t)(64 - startBit);
        if (room > 32) room = 32;
        uint8_t len      = (uint8_t)(1 + xorshift32() % room);
        bool    isSigned = (xorshift32() & 1) != 0;

        ChannelDef def = makeDef(startBit, len, true, isSigned,
                                 1.0f, 0.0f, 1.0f, 4, true);
        int64_t got = 0;
        TEST_ASSERT_TRUE(ChannelEngine::extractRaw(d, 8, def, got));

        int64_t want = refExtractBE(d, startBit, len, isSigned);
        if (got != want) {
            char msg[192];
            snprintf(msg, sizeof(msg),
                     "iter %d startBit %u len %u signed %d: got %lld want %lld",
                     iter, (unsigned)startBit, (unsigned)len, (int)isSigned,
                     (long long)got, (long long)want);
            TEST_FAIL_MESSAGE(msg);
        }
    }
}

void test_extract_aligned_little_endian_sweep(void) {
    rngState = 0x0BADC0DEu;
    for (int rep = 0; rep < 200; rep++) {
        uint8_t d[8];
        for (int i = 0; i < 8; i++) d[i] = (uint8_t)(xorshift32() & 0xFF);

        for (uint8_t startBit = 0; startBit <= 56; startBit += 8) {
            for (uint8_t nb = 1; nb <= 4; nb++) {
                uint8_t len = (uint8_t)(nb * 8);
                if ((uint16_t)startBit + len > 64) continue;
                bool isSigned = (xorshift32() & 1) != 0;

                ChannelDef def = makeDef(startBit, len, false, isSigned,
                                         1.0f, 0.0f, 1.0f, 4, true);
                int64_t got = 0;
                TEST_ASSERT_TRUE(ChannelEngine::extractRaw(d, 8, def, got));
                assertRaw(refExtractLE(d, startBit, len, isSigned), got,
                          "aligned LE sweep");
            }
        }
    }
}

// Byte equations must be exactly the bit equations that span whole bytes:
// bytesToUInt(raw,s,n) == bitsToUInt(raw, s*8, n*8).
void test_bytes_equals_bits(void) {
    rngState = 0x5EEDF00Du;
    for (int rep = 0; rep < 500; rep++) {
        uint8_t d[8];
        for (int i = 0; i < 8; i++) d[i] = (uint8_t)(xorshift32() & 0xFF);
        for (uint8_t s = 0; s < 8; s++) {
            for (uint8_t n = 1; n <= 4 && s + n <= 8; n++) {
                ChannelDef byteDef = makeDef((uint8_t)(s * 8), (uint8_t)(n * 8),
                                             true, false, 1.0f, 0.0f, 1.0f, 4, false);
                int64_t viaBits = 0;
                TEST_ASSERT_TRUE(ChannelEngine::extractRaw(d, 8, byteDef, viaBits));

                int64_t want = 0;
                for (uint8_t k = 0; k < n; k++) want = (want << 8) | d[s + k];
                assertRaw(want, viaBits, "bytesToUInt == bitsToUInt");
            }
        }
    }
}

// =============================================================================
// Hostile pass: guards, rounding, and whole-domain equivalence
// =============================================================================

// -----------------------------------------------------------------------------
// Null pointers and out-of-spec dlc must be refused, never dereferenced.
// -----------------------------------------------------------------------------
void test_null_and_oversize_dlc(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    const uint8_t d[8] = { 0x0C, 0x80, 0, 0, 0, 0, 0, 0 };

    int64_t raw = 0;
    ChannelDef def = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    TEST_ASSERT_FALSE(ChannelEngine::extractRaw(0, 8, def, raw));

    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x202, 0, 8, out,
                                                    ChannelEngine::MAX_CHANNELS));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x202, d, 8, 0,
                                                    ChannelEngine::MAX_CHANNELS));

    // usb8dev already caps dlc at 8; extractRaw clamps again so a malformed
    // adapter frame can never index past the 8-byte CANFrame payload.
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)e.process(0x202, d, 255, out,
                                                    ChannelEngine::MAX_CHANNELS));
    const uint8_t rpm[2] = { 0x03, 0x20 };
    assertOut(out, 3, PID(IX_RPM), rpm, 2, "dlc 255 clamped to 8");
}

// -----------------------------------------------------------------------------
// The dlc guard must be exact, and bytes the frame did not carry must not be
// able to influence a decode. Canary fuzz: vary the tail, demand identical
// results.
// -----------------------------------------------------------------------------
void test_no_read_past_dlc(void) {
    rngState = 0xDEADBEEFu;
    for (int iter = 0; iter < 5000; iter++) {
        uint8_t a[8], b[8];
        for (int i = 0; i < 8; i++) a[i] = (uint8_t)(xorshift32() & 0xFF);
        memcpy(b, a, sizeof(b));

        uint8_t dlc      = (uint8_t)(xorshift32() % 9);          // 0..8
        uint8_t startBit = (uint8_t)(xorshift32() % 64);
        uint8_t room     = (uint8_t)(64 - startBit);
        if (room > 32) room = 32;
        uint8_t len      = (uint8_t)(1 + xorshift32() % room);

        // scribble over everything the frame did not carry
        for (int i = dlc; i < 8; i++) b[i] = (uint8_t)~a[i];

        ChannelDef def = makeDef(startBit, len, true, false,
                                 1.0f, 0.0f, 1.0f, 4, false);
        int64_t va = 0, vb = 0;
        bool oka = ChannelEngine::extractRaw(a, dlc, def, va);
        bool okb = ChannelEngine::extractRaw(b, dlc, def, vb);

        bool wantOk = ((uint16_t)startBit + len) <= (uint16_t)dlc * 8;
        if (oka != wantOk || okb != wantOk || (oka && va != vb)) {
            char msg[192];
            snprintf(msg, sizeof(msg),
                     "iter %d dlc %u startBit %u len %u: ok %d/%d want %d, %lld vs %lld",
                     iter, (unsigned)dlc, (unsigned)startBit, (unsigned)len,
                     (int)oka, (int)okb, (int)wantOk, (long long)va, (long long)vb);
            TEST_FAIL_MESSAGE(msg);
        }
    }
}

// A frame too short for a channel must leave its previous reading alone --
// never a stale-looking fabrication, never a clobber.
void test_short_frame_preserves_last_value(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    int64_t raw = 0;
    float   phys = 0.0f;

    uint8_t full[8];
    memset(full, 0, sizeof(full));
    full[3] = 0x01; full[4] = 0x90;                  // brake raw 400
    e.process(0x078, full, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(e.lastValue(IX_BRAKE, raw, phys));
    assertRaw(400, raw, "brake seeded");

    // same id, truncated frame: brake needs 40 bits, so nothing is emitted...
    uint8_t shortFrame[8];
    memset(shortFrame, 0xFF, sizeof(shortFrame));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x078, shortFrame, 4, out,
                                                    ChannelEngine::MAX_CHANNELS));
    // ...and the last good reading survives untouched
    TEST_ASSERT_TRUE(e.lastValue(IX_BRAKE, raw, phys));
    assertRaw(400, raw, "brake after short frame");
    assertNear(61.5, phys, 0.001, "brake phys after short frame");

    // a channel that has never decoded stays "no value", not zero-valued
    TEST_ASSERT_FALSE(e.lastValue(IX_RPM, raw, phys));
}

// -----------------------------------------------------------------------------
// Rounding is llround (ties away from zero), on binary-exact fixtures so the
// expectation cannot drift with float representation.
// -----------------------------------------------------------------------------
void test_rounding_ties_away_from_zero(void) {
    uint8_t out[8];

    ChannelDef pos = makeDef(0, 16, true, false, 0.5f, 0.0f, 1.0f, 2, true);
    TEST_ASSERT_EQUAL_UINT8(2, ChannelEngine::encodeOut(pos, 0.5, out));
    TEST_ASSERT_EQUAL_UINT8(0x01, out[1]);                    // 0.5 -> 1
    ChannelEngine::encodeOut(pos, 1.5, out);
    TEST_ASSERT_EQUAL_UINT8(0x02, out[1]);                    // 1.5 -> 2
    ChannelEngine::encodeOut(pos, -0.5, out);
    TEST_ASSERT_EQUAL_UINT8(0xFF, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0xFF, out[1]);                    // -0.5 -> -1
    ChannelEngine::encodeOut(pos, -1.5, out);
    TEST_ASSERT_EQUAL_UINT8(0xFE, out[1]);                    // -1.5 -> -2

    // ...and on the real seed: brake 0.25x-38.5 lands exactly on .5 ties
    ChannelEngine e;
    e.seedMazdaNd2();
    ChannelEngine::Out o[ChannelEngine::MAX_CHANNELS];
    uint8_t d[8];

    memset(d, 0, sizeof(d));
    d[3] = 0x00; d[4] = 0x9C;                                 // raw 156 -> 0.5 %
    size_t n = e.process(0x078, d, 8, o, ChannelEngine::MAX_CHANNELS);
    const uint8_t one[1] = { 0x01 };
    assertOut(o, n, PID(IX_BRAKE), one, 1, "brake tie 0.5 -> 1");
    // BrakePos at raw 156 is exactly 0.0 (156/2.56 - 156/2.56)
    const uint8_t zero[1] = { 0x00 };
    assertOut(o, n, PID(IX_BRAKEPOS), zero, 1, "brakepos raw 156 -> 0");

    // one count below baseline clamps rather than going negative
    memset(d, 0, sizeof(d));
    d[3] = 0x00; d[4] = 0x9B;                                 // raw 155
    n = e.process(0x078, d, 8, o, ChannelEngine::MAX_CHANNELS);
    assertOut(o, n, PID(IX_BRAKEPOS), zero, 1, "brakepos raw 155 clamps to 0");
}

// -----------------------------------------------------------------------------
// Synthetic ids must stay 29-bit and well clear of real 11-bit bus traffic.
// -----------------------------------------------------------------------------
void test_synthetic_pid_range(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    for (size_t i = 0; i < e.channelCount(); i++) {
        uint32_t pid = e.channel(i)->outPid;
        TEST_ASSERT_TRUE(pid >= CHANNEL_PID_BASE);
        TEST_ASSERT_TRUE(pid < 0x20000000UL);      // fits the 29-bit extended id
        TEST_ASSERT_TRUE(pid > 0x7FFUL);           // never aliases a standard id
    }
}

// -----------------------------------------------------------------------------
// Write a field the naive way, MSB-first per RaceChrono bit indexing. Used to
// build sweep fixtures -- and, by construction, an independent round-trip check
// on extractRaw.
// -----------------------------------------------------------------------------
static void setBitsBE(uint8_t* data, uint8_t startBit, uint8_t len, uint64_t value) {
    for (uint8_t k = 0; k < len; k++) {
        uint8_t bit = (uint8_t)((value >> (len - 1 - k)) & 1ULL);
        uint8_t i   = (uint8_t)(startBit + k);
        uint8_t msk = (uint8_t)(0x80u >> (i & 7));
        if (bit) data[i >> 3] |= msk;
        else     data[i >> 3] &= (uint8_t)~msk;
    }
}

// The doc's equations, transcribed verbatim in RaceChrono form. This is the
// ground truth the linear scale/offset form must reproduce -- for every raw
// value in the field, not just the hand-picked fixtures.
static double refPhysicalFromDoc(size_t ix, int64_t x) {
    switch (ix) {
        case IX_RPM:      return (double)x / 4.0;
        case IX_THROTTLE: return (double)x / 2.5;
        case IX_SPEED:    return (double)x / 360.0;
        case IX_STEERING: {
            // Doc equation, then the firmware's +/-600 deg rail (I3/§F7): raw
            // beyond ~22000 is physically unreachable on an ND2 rack and would
            // otherwise saturate the s16 output at -3276.8 deg.
            double v = (16000.0 - (double)x) * 0.1;
            if (v < -600.0) v = -600.0;
            if (v >  600.0) v =  600.0;
            return v;
        }
        case IX_BRAKE: {
            double v = ((double)x - 154.0);
            if (v < 0) v = 0;
            v /= 4.0;
            return v > 100.0 ? 100.0 : v;
        }
        case IX_BRAKEPOS: {
            double v = ((double)x - 156.0);
            if (v < 0) v = 0;
            v /= 2.56;
            return v > 100.0 ? 100.0 : v;
        }
        case IX_COOLANT:
        case IX_IAT:      return (double)x - 40.0;
        default:          return ((double)x - 10000.0) / 360.0;   // wheels
    }
}

// -----------------------------------------------------------------------------
// Whole-domain equivalence sweep -- the strongest check in the suite.
//
// For EVERY value the field can hold, on every seeded channel, end to end
// through process():
//   * extraction round-trips the value written by an independent bit-writer;
//   * the linear scale/offset form matches the doc's RaceChrono equation;
//   * the emitted bytes, read back with RaceChrono's own big-endian accessor,
//     are the correctly rounded (or range-saturated) integer -- so a wraparound
//     anywhere in the domain is impossible;
//   * the emitted integer is monotonic in raw, in the direction of the scale.
// -----------------------------------------------------------------------------
static void sweepChannel(size_t ix) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const ChannelDef* def = e.channel(ix);
    TEST_ASSERT_NOT_NULL(def);

    const uint8_t len = def->bitLength;
    int64_t lo, hi;
    if (def->isSigned) {
        hi =  ((int64_t)1 << (len - 1)) - 1;
        lo = -((int64_t)1 << (len - 1));
    } else {
        hi = ((int64_t)1 << len) - 1;
        lo = 0;
    }

    // the emitted integer's representable range
    long long outLo, outHi;
    if (def->outSigned) {
        outHi =  ((long long)1 << (8 * def->outBytes - 1)) - 1;
        outLo = -((long long)1 << (8 * def->outBytes - 1));
    } else {
        outHi = ((long long)1 << (8 * def->outBytes)) - 1;
        outLo = 0;
    }

    // a reader def matching the emitted encoding: this is how RaceChrono sees it
    ChannelDef reader = makeDef(0, (uint8_t)(8 * def->outBytes), true,
                                def->outSigned, 1.0f, 0.0f, 1.0f, 4, true);

    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    bool     havePrev = false;
    int64_t  prevOut  = 0;
    const bool rising = def->scale > 0.0f;

    for (int64_t x = lo; x <= hi; x++) {
        uint8_t data[8];
        memset(data, 0, sizeof(data));
        setBitsBE(data, def->startBit, len,
                  (uint64_t)x & (len >= 64 ? ~0ULL : ((1ULL << len) - 1)));

        size_t n = e.process(def->sourceId, data, 8, out,
                             ChannelEngine::MAX_CHANNELS);
        const ChannelEngine::Out* o = findPid(out, n, def->outPid);
        if (!o) {
            char msg[160];
            snprintf(msg, sizeof(msg), "sweep ch %u raw %lld: no output",
                     (unsigned)ix, (long long)x);
            TEST_FAIL_MESSAGE(msg);
            return;
        }

        // 1. extraction round-trip
        int64_t gotRaw = 0;
        float   gotPhys = 0.0f;
        TEST_ASSERT_TRUE(e.lastValue(ix, gotRaw, gotPhys));
        if ((int64_t)gotRaw != x) {
            char msg[160];
            snprintf(msg, sizeof(msg), "sweep ch %u: raw round-trip %lld != %lld",
                     (unsigned)ix, (long long)gotRaw, (long long)x);
            TEST_FAIL_MESSAGE(msg);
            return;
        }

        // 2. + 3. doc equation vs emitted integer, read back RaceChrono-style
        double want = refPhysicalFromDoc(ix, x) * (double)def->outMul;
        int64_t got = 0;
        TEST_ASSERT_TRUE(ChannelEngine::extractRaw(o->data, o->dlc, reader, got));

        bool ok;
        if (want > (double)outHi)      ok = (got == outHi);
        else if (want < (double)outLo) ok = (got == outLo);
        else                           ok = (fabs((double)got - want) <= 0.5 + 1e-4);
        if (!ok) {
            char msg[192];
            snprintf(msg, sizeof(msg),
                     "sweep ch %u raw %lld: emitted %lld, doc equation wants %.6f",
                     (unsigned)ix, (long long)x, (long long)got, want);
            TEST_FAIL_MESSAGE(msg);
            return;
        }

        // 4. monotonic in the direction of the scale (a wrap would break this)
        if (havePrev) {
            bool mono = rising ? (got >= prevOut) : (got <= prevOut);
            if (!mono) {
                char msg[192];
                snprintf(msg, sizeof(msg),
                         "sweep ch %u raw %lld: %lld after %lld breaks monotonicity",
                         (unsigned)ix, (long long)x, (long long)got,
                         (long long)prevOut);
                TEST_FAIL_MESSAGE(msg);
                return;
            }
        }
        prevOut  = got;
        havePrev = true;
    }
}

void test_sweep_all_seeded_channels(void) {
    for (size_t ix = 0; ix < IX_COUNT; ix++) sweepChannel(ix);
}

// -----------------------------------------------------------------------------
// Encode/decode contract closure on arbitrary defs: whatever encodeOut writes,
// a RaceChrono-style big-endian read of those bytes returns.
// -----------------------------------------------------------------------------
void test_encode_read_back_round_trip(void) {
    rngState = 0xA5A5F00Du;
    for (int iter = 0; iter < 20000; iter++) {
        uint8_t  nb       = (uint8_t)(1 + xorshift32() % 4);
        bool     outSign  = (xorshift32() & 1) != 0;
        // physical spread well past the range so saturation is exercised hard
        double   phys     = ((double)(int32_t)xorshift32()) / 1000.0;

        ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, nb, outSign);
        uint8_t bytes[8];
        TEST_ASSERT_EQUAL_UINT8(nb, ChannelEngine::encodeOut(d, phys, bytes));

        long long outLo, outHi;
        if (outSign) {
            outHi =  ((long long)1 << (8 * nb - 1)) - 1;
            outLo = -((long long)1 << (8 * nb - 1));
        } else {
            outHi = ((long long)1 << (8 * nb)) - 1;
            outLo = 0;
        }
        long long want = llround(phys);
        if (want > outHi) want = outHi;
        if (want < outLo) want = outLo;

        ChannelDef reader = makeDef(0, (uint8_t)(8 * nb), true, outSign,
                                    1.0f, 0.0f, 1.0f, 4, true);
        int64_t got = 0;
        TEST_ASSERT_TRUE(ChannelEngine::extractRaw(bytes, nb, reader, got));
        if (got != want) {
            char msg[192];
            snprintf(msg, sizeof(msg),
                     "iter %d nb %u signed %d phys %.3f: read back %lld want %lld",
                     iter, (unsigned)nb, (int)outSign, phys,
                     (long long)got, want);
            TEST_FAIL_MESSAGE(msg);
        }
    }
}

// =============================================================================
// I2 hardening: hand-edited profiles reach these two functions directly
// =============================================================================

// A profile file can carry a non-finite float (1e999 parses to Inf, and a bad
// edit can produce NaN downstream). The math is defensive about it, but a
// channel whose formula is not a number is meaningless -- reject it at the door
// instead of emitting 0 or a saturated value forever.
void test_valid_def_rejects_nonfinite(void) {
    ChannelDef ok = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    TEST_ASSERT_TRUE(ChannelEngine::validDef(ok));

    static const float BAD[3] = { NAN, INFINITY, -INFINITY };
    for (int i = 0; i < 3; i++) {
        ChannelDef d;
        d = ok; d.scale   = BAD[i]; TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
        d = ok; d.offset  = BAD[i]; TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
        d = ok; d.outMul  = BAD[i]; TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
        d = ok; d.clampLo = BAD[i]; TEST_ASSERT_FALSE(ChannelEngine::validDef(d));
        d = ok; d.clampHi = BAD[i]; TEST_ASSERT_FALSE(ChannelEngine::validDef(d));

        // ...and the table never grows on one, nor does extraction run on one
        ChannelEngine e;
        e.clear();
        d = ok; d.scale = BAD[i];
        TEST_ASSERT_FALSE(e.addChannel(d));
        TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.channelCount());
        uint8_t data[8];
        memset(data, 0xFF, sizeof(data));
        int64_t raw = 0;
        TEST_ASSERT_FALSE(ChannelEngine::extractRaw(data, 8, d, raw));
    }

    // Finite extremes are still legal: only NaN and the infinities are refused.
    ChannelDef big = ok;
    big.scale   =  3.0e38f;
    big.offset  = -3.0e38f;
    big.outMul  =  3.0e38f;
    big.clampLo = -3.0e38f;
    big.clampHi =  3.0e38f;
    TEST_ASSERT_TRUE(ChannelEngine::validDef(big));
    ChannelDef tiny = ok;
    tiny.scale = 1.0e-38f;
    TEST_ASSERT_TRUE(ChannelEngine::validDef(tiny));
}

// Two channels sharing a synthetic id would emit contradictory frames under one
// RaceChrono channel. The table's invariant is that outPid is unique no matter
// who calls addChannel (boot seed, profile load, I3's /api/channels CRUD) --
// and an existing channel is NEVER renumbered, because the owner's RaceChrono
// mapping must not shift under a live edit.
void test_add_channel_pid_uniqueness(void) {
    ChannelEngine e;
    e.clear();

    ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    d.outPid = CHANNEL_PID_BASE + 5;
    TEST_ASSERT_TRUE(e.addChannel(d));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 5, e.channel(0)->outPid);

    // duplicate: the newcomer moves to the lowest free slot, the incumbent stays
    TEST_ASSERT_TRUE(e.addChannel(d));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 5, e.channel(0)->outPid);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 0, e.channel(1)->outPid);

    // 0 means "assign one for me"
    ChannelDef zero = d;
    zero.outPid = 0;
    TEST_ASSERT_TRUE(e.addChannel(zero));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 1, e.channel(2)->outPid);

    // I3 (§F10) TIGHTENED this: the table used to honour any distinct id
    // verbatim and left range policy to the API layer. It now enforces the
    // reserved window itself (defense in depth -- profile load and /api/channels
    // both funnel through here), re-homing rather than dropping the channel.
    ChannelDef off = d;
    off.outPid = 12345;
    TEST_ASSERT_TRUE(e.addChannel(off));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 2, e.channel(3)->outPid);

    // both edges of the window are still honoured verbatim
    ChannelDef edgeLo = d, edgeHi = d;
    edgeLo.outPid = CHANNEL_PID_BASE + 200;
    edgeHi.outPid = CHANNEL_PID_BASE + 255;
    TEST_ASSERT_TRUE(e.addChannel(edgeLo));
    TEST_ASSERT_TRUE(e.addChannel(edgeHi));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 200, e.channel(4)->outPid);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 255, e.channel(5)->outPid);

    // ...and one step outside either edge is not
    ChannelDef justUnder = d, justOver = d;
    justUnder.outPid = CHANNEL_PID_BASE - 1;
    justOver.outPid  = CHANNEL_PID_BASE + 256;
    TEST_ASSERT_TRUE(e.addChannel(justUnder));
    TEST_ASSERT_TRUE(e.addChannel(justOver));
    TEST_ASSERT_TRUE(ChannelEngine::pidInRange(e.channel(6)->outPid));
    TEST_ASSERT_TRUE(ChannelEngine::pidInRange(e.channel(7)->outPid));

    // filling the table with one repeated id still yields 32 distinct ids
    e.clear();
    ChannelDef same = d;
    same.outPid = CHANNEL_PID_BASE + 100;
    for (size_t i = 0; i < ChannelEngine::MAX_CHANNELS; i++) {
        TEST_ASSERT_TRUE(e.addChannel(same));
    }
    for (size_t i = 0; i < e.channelCount(); i++) {
        for (size_t j = i + 1; j < e.channelCount(); j++) {
            if (e.channel(i)->outPid == e.channel(j)->outPid) {
                char msg[128];
                snprintf(msg, sizeof(msg), "channels %u/%u share pid 0x%08lX",
                         (unsigned)i, (unsigned)j,
                         (unsigned long)e.channel(i)->outPid);
                TEST_FAIL_MESSAGE(msg);
            }
        }
    }

    // a seeded profile plus a colliding addition: the 12 seeded ids are untouched
    e.seedMazdaNd2();
    ChannelDef collide = d;
    collide.outPid = CHANNEL_PID_BASE + 0;
    TEST_ASSERT_TRUE(e.addChannel(collide));
    for (size_t i = 0; i < IX_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)i, e.channel(i)->outPid);
    }
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)IX_COUNT,
                             e.channel(IX_COUNT)->outPid);

    // and the frames actually emitted for one source id carry distinct pids
    e.clear();
    ChannelDef c1 = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    c1.sourceId = 0x202;
    c1.outPid   = CHANNEL_PID_BASE + 3;
    ChannelDef c2 = c1;
    c2.startBit = 16;
    TEST_ASSERT_TRUE(e.addChannel(c1));
    TEST_ASSERT_TRUE(e.addChannel(c2));
    const uint8_t frame[8] = { 0x0C, 0x80, 0x1C, 0x20, 0, 0, 0, 0 };
    ChannelEngine::Out out[4];
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)e.process(0x202, frame, 8, out, 4));
    TEST_ASSERT_TRUE(out[0].pid != out[1].pid);
}

// =============================================================================
// I3: live table editing, int64 raw, seed reset
// =============================================================================

// -----------------------------------------------------------------------------
// updateChannel: an edit may change the formula but never the identity
// -----------------------------------------------------------------------------
void test_update_channel(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const uint32_t rpmPid = e.channel(IX_RPM)->outPid;

    // give the channel a decoded value, so we can watch it be forgotten
    const uint8_t d202[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0, 0, 0 };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    e.process(0x202, d202, 8, out, ChannelEngine::MAX_CHANNELS);
    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw, phys));

    // a valid edit lands, and the last value is dropped with it
    ChannelDef ed = *e.channel(IX_RPM);
    ed.scale = 0.5f;
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, ed));
    TEST_ASSERT_TRUE(bitsEqualF(0.5f, e.channel(IX_RPM)->scale));
    TEST_ASSERT_FALSE(e.lastValue(IX_RPM, raw, phys));
    TEST_ASSERT_EQUAL_UINT32(rpmPid, e.channel(IX_RPM)->outPid);

    // the new formula is what actually decodes now
    e.process(0x202, d202, 8, out, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw, phys));
    assertRaw(4000, raw, "update rpm raw");
    assertNear(2000.0, phys, 0.001, "update rpm phys");

    // a caller-supplied pid is IGNORED -- even a free one, even a taken one
    ChannelDef moved = *e.channel(IX_RPM);
    moved.outPid = CHANNEL_PID_BASE + 99;
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, moved));
    TEST_ASSERT_EQUAL_UINT32(rpmPid, e.channel(IX_RPM)->outPid);
    moved.outPid = e.channel(IX_SPEED)->outPid;
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, moved));
    TEST_ASSERT_EQUAL_UINT32(rpmPid, e.channel(IX_RPM)->outPid);
    TEST_ASSERT_TRUE(e.channel(IX_RPM)->outPid != e.channel(IX_SPEED)->outPid);

    // an INVALID def changes nothing at all
    ChannelDef before = *e.channel(IX_SPEED);
    ChannelDef bad = before;
    bad.bitLength = 33;
    TEST_ASSERT_FALSE(e.updateChannel(IX_SPEED, bad));
    bad = before;
    bad.scale = (float)NAN;
    TEST_ASSERT_FALSE(e.updateChannel(IX_SPEED, bad));
    TEST_ASSERT_EQUAL_MEMORY(&before, e.channel(IX_SPEED), sizeof(ChannelDef));

    // out of range is refused, not clamped onto some other channel
    TEST_ASSERT_FALSE(e.updateChannel(IX_COUNT, before));
    TEST_ASSERT_FALSE(e.updateChannel((size_t)-1, before));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)IX_COUNT, (uint32_t)e.channelCount());
}

// -----------------------------------------------------------------------------
// removeChannel: the table and its parallel value arrays shift together
// -----------------------------------------------------------------------------
void test_remove_channel(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    // decode once so several channels carry a value
    const uint8_t d202[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0, 0, 0 };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    e.process(0x202, d202, 8, out, ChannelEngine::MAX_CHANNELS);

    ChannelDef after = *e.channel(IX_THROTTLE);
    const uint32_t throttlePid = after.outPid;
    int64_t rawT = 0;
    float   physT = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_THROTTLE, rawT, physT));

    // drop RPM (index 0): everything above it shifts down one...
    TEST_ASSERT_TRUE(e.removeChannel(IX_RPM));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)IX_COUNT - 1, (uint32_t)e.channelCount());
    TEST_ASSERT_EQUAL_STRING("Throttle", e.channel(0)->name);
    TEST_ASSERT_EQUAL_MEMORY(&after, e.channel(0), sizeof(ChannelDef));

    // ...taking its decoded value with it, at the NEW index
    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(0, raw, phys));
    assertRaw(rawT, raw, "shifted throttle raw");
    TEST_ASSERT_TRUE(bitsEqualF(physT, phys));

    // the freed pid is reusable, and the table stays unique
    ChannelDef add = makeDef(0, 8, true, false, 1.0f, 0.0f, 1.0f, 1, false);
    add.outPid = 0;
    TEST_ASSERT_TRUE(e.addChannel(add));
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 0, e.channel(e.channelCount() - 1)->outPid);
    for (size_t i = 0; i < e.channelCount(); i++) {
        for (size_t j = i + 1; j < e.channelCount(); j++) {
            TEST_ASSERT_TRUE(e.channel(i)->outPid != e.channel(j)->outPid);
        }
    }
    TEST_ASSERT_EQUAL_UINT32(throttlePid, e.channel(0)->outPid);   // never renumbered

    // out-of-range removes are refused and change nothing
    size_t n = e.channelCount();
    TEST_ASSERT_FALSE(e.removeChannel(n));
    TEST_ASSERT_FALSE(e.removeChannel((size_t)-1));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)n, (uint32_t)e.channelCount());

    // removing the LAST entry is the boundary case
    TEST_ASSERT_TRUE(e.removeChannel(n - 1));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)n - 1, (uint32_t)e.channelCount());

    // draining the table completely leaves it empty and decoding nothing
    while (e.channelCount() > 0) TEST_ASSERT_TRUE(e.removeChannel(0));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)e.process(0x202, d202, 8, out, 4));
    TEST_ASSERT_FALSE(e.lastValue(0, raw, phys));
}

// -----------------------------------------------------------------------------
// A pid outside the reserved window is re-homed, never honoured
// -----------------------------------------------------------------------------
void test_add_channel_pid_range(void) {
    static const uint32_t OFF[] = {
        0x202,                       // a real bus id -- the dangerous case
        1,
        CHANNEL_PID_BASE - 1,
        CHANNEL_PID_BASE + 256,
        CHANNEL_PID_BASE + 300,
        0xFFFFFFFFUL,
    };
    for (size_t k = 0; k < sizeof(OFF) / sizeof(OFF[0]); k++) {
        ChannelEngine e;
        ChannelDef d = makeDef(0, 16, true, false, 1.0f, 0.0f, 1.0f, 2, false);
        d.outPid = OFF[k];
        TEST_ASSERT_TRUE(e.addChannel(d));
        if (e.channel(0)->outPid != CHANNEL_PID_BASE) {
            char msg[128];
            snprintf(msg, sizeof(msg), "pid 0x%08lX re-homed to 0x%08lX, wanted base",
                     (unsigned long)OFF[k], (unsigned long)e.channel(0)->outPid);
            TEST_FAIL_MESSAGE(msg);
        }
        TEST_ASSERT_TRUE(ChannelEngine::pidInRange(e.channel(0)->outPid));
    }

    // the predicate itself, at both edges
    TEST_ASSERT_FALSE(ChannelEngine::pidInRange(0));
    TEST_ASSERT_FALSE(ChannelEngine::pidInRange(CHANNEL_PID_BASE - 1));
    TEST_ASSERT_TRUE(ChannelEngine::pidInRange(CHANNEL_PID_BASE));
    TEST_ASSERT_TRUE(ChannelEngine::pidInRange(CHANNEL_PID_BASE + 255));
    TEST_ASSERT_FALSE(ChannelEngine::pidInRange(CHANNEL_PID_BASE + 256));
}

// -----------------------------------------------------------------------------
// int64 last raw: a full 32-bit unsigned field must not read back as -1
// -----------------------------------------------------------------------------
void test_last_value_is_64_bit(void) {
    ChannelEngine e;
    ChannelDef d = makeDef(0, 32, true, false, 1.0f, 0.0f, 1.0f, 4, false);
    d.sourceId = 0x321;
    TEST_ASSERT_TRUE(e.addChannel(d));

    const uint8_t all1[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0 };
    ChannelEngine::Out out[2];
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)e.process(0x321, all1, 8, out, 2));

    int64_t raw = 0;
    float   phys = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(0, raw, phys));
    assertRaw(4294967295LL, raw, "u32 field last raw");   // int32 would say -1

    // the signed reading of the same bytes is genuinely -1, and still exact
    ChannelEngine se;
    ChannelDef sd = d;
    sd.isSigned = true;
    sd.outSigned = true;
    TEST_ASSERT_TRUE(se.addChannel(sd));
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)se.process(0x321, all1, 8, out, 2));
    TEST_ASSERT_TRUE(se.lastValue(0, raw, phys));
    assertRaw(-1, raw, "s32 field last raw");

    // and the largest positive signed 32-bit value round-trips
    const uint8_t maxPos[8] = { 0x7F, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0 };
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)se.process(0x321, maxPos, 8, out, 2));
    TEST_ASSERT_TRUE(se.lastValue(0, raw, phys));
    assertRaw(2147483647LL, raw, "s32 max last raw");
}

// -----------------------------------------------------------------------------
// Steering clamp (+/-600 deg), the seed change I3 owes
// -----------------------------------------------------------------------------
void test_steering_clamp(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    const ChannelDef* st = e.channel(IX_STEERING);
    TEST_ASSERT_TRUE(bitsEqualF(-600.0f, st->clampLo));
    TEST_ASSERT_TRUE(bitsEqualF(600.0f,  st->clampHi));

    // raw, physical (clamped), emitted s16 (x10)
    static const struct { uint16_t raw; double phys; int32_t out; } CASES[] = {
        { 16000,  0.0,    0     },   // centre
        { 10600,  540.0,  5400  },   // full lock left, inside the rail
        { 21400, -540.0, -5400  },   // full lock right, inside the rail
        { 3000,   600.0,  6000  },   // beyond travel -> clamped high
        { 0,      600.0,  6000  },
        { 60000, -600.0, -6000  },   // beyond travel -> clamped low
        { 65535, -600.0, -6000  },
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        uint8_t d[8];
        memset(d, 0, sizeof(d));
        d[0] = (uint8_t)(CASES[i].raw >> 8);
        d[1] = (uint8_t)(CASES[i].raw & 0xFF);

        ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
        size_t n = e.process(0x086, d, 8, out, ChannelEngine::MAX_CHANNELS);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)n);

        int64_t raw = 0;
        float   phys = 0.0f;
        TEST_ASSERT_TRUE(e.lastValue(IX_STEERING, raw, phys));
        assertRaw((int64_t)CASES[i].raw, raw, "steering clamp raw");
        assertNear(CASES[i].phys, phys, 0.001, "steering clamp phys");

        // read the emitted bytes back the way RaceChrono would
        ChannelDef reader = makeDef(0, 16, true, true, 1.0f, 0.0f, 1.0f, 4, true);
        int64_t got = 0;
        TEST_ASSERT_TRUE(ChannelEngine::extractRaw(out[0].data, out[0].dlc, reader, got));
        assertRaw(CASES[i].out, got, "steering clamp emitted");
    }
}

// -----------------------------------------------------------------------------
// Reset to the verified default, and the name lookup behind it
// -----------------------------------------------------------------------------
void test_seed_index_for_name(void) {
    static const char* NAMES[IX_COUNT] = {
        "RPM", "Throttle", "Speed", "Steering", "Brake", "BrakePos",
        "Coolant", "IAT", "WheelFL", "WheelFR", "WheelRL", "WheelRR"
    };
    for (size_t i = 0; i < IX_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT((int)i, nd2SeedIndexForName(NAMES[i]));
    }
    // case-sensitive, and no accidental prefix/empty/NULL matches
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName("rpm"));
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName("RP"));
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName("RPM2"));
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName(""));
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName(0));
}

void test_reset_to_seed_default(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    // wreck the RPM channel the way a tuning session might
    ChannelDef m = *e.channel(IX_RPM);
    const uint32_t pid = m.outPid;
    m.scale   = 1.25f;
    m.offset  = -7.5f;
    m.clampLo = -10.0f;
    m.clampHi = 10.0f;
    m.enabled = false;
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, m));

    // reset = copy the seed row back, keeping the current pid
    int si = nd2SeedIndexForName(e.channel(IX_RPM)->name);
    TEST_ASSERT_EQUAL_INT((int)IX_RPM, si);
    ChannelDef seed = nd2SeedChannel((size_t)si);
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, seed));

    const ChannelDef* got = e.channel(IX_RPM);
    TEST_ASSERT_EQUAL_UINT32(pid, got->outPid);          // identity survives
    seed.outPid = pid;                                   // ...and is the only diff
    TEST_ASSERT_EQUAL_MEMORY(&seed, got, sizeof(ChannelDef));

    // a renamed channel loses the link, which is the documented behaviour
    ChannelDef renamed = *e.channel(IX_SPEED);
    snprintf(renamed.name, sizeof(renamed.name), "VehSpeed");
    TEST_ASSERT_TRUE(e.updateChannel(IX_SPEED, renamed));
    TEST_ASSERT_EQUAL_INT(-1, nd2SeedIndexForName(e.channel(IX_SPEED)->name));
}

// =============================================================================
// I3 stage 3 -- hostile QA pass over the live-editing surface
// =============================================================================
// The stage-2 tests above check hand-picked CRUD cases. These check the
// PROPERTIES those cases are examples of, because /api/channels lets a client
// drive add/update/remove/reset in any order it likes, and the one thing that
// must never happen is a synthetic PID moving under a mapping the owner already
// built in RaceChrono (CAMPAIGN decision 8).
// -----------------------------------------------------------------------------
static void failfE(const char* fmt, ...) {
    char msg[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    TEST_FAIL_MESSAGE(msg);
}

static uint32_t engRng = 1u;
static uint32_t erand(void) {
    uint32_t x = engRng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    engRng = x;
    return x;
}

// Host-side mirror of the table: name tag + the pid the engine handed out when
// the channel was added. Any divergence is a bug in add/update/remove.
struct MirrorRow { char tag[24]; uint32_t pid; };

static bool assertMirror(ChannelEngine& e, const MirrorRow* mir, size_t n,
                         int step, const char* what) {
    if (e.channelCount() != n) {
        failfE("%s step %d: count %u, expected %u", what, step,
               (unsigned)e.channelCount(), (unsigned)n);
        return false;
    }
    if (e.channel(n) != 0) {
        failfE("%s step %d: channel(%u) is readable past the end", what, step,
               (unsigned)n);
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        const ChannelDef* c = e.channel(i);
        if (!c) { failfE("%s step %d: channel(%u) null", what, step, (unsigned)i); return false; }
        if (strcmp(c->name, mir[i].tag) != 0) {
            failfE("%s step %d: slot %u holds '%s', expected '%s'", what, step,
                   (unsigned)i, c->name, mir[i].tag);
            return false;
        }
        if (c->outPid != mir[i].pid) {
            failfE("%s step %d: '%s' pid moved %lu -> %lu", what, step, c->name,
                   (unsigned long)mir[i].pid, (unsigned long)c->outPid);
            return false;
        }
        if (!ChannelEngine::pidInRange(c->outPid)) {
            failfE("%s step %d: '%s' pid %lu outside the synthetic window", what,
                   step, c->name, (unsigned long)c->outPid);
            return false;
        }
        for (size_t j = i + 1; j < n; j++) {
            if (e.channel(j)->outPid == c->outPid) {
                failfE("%s step %d: slots %u/%u share pid %lu", what, step,
                       (unsigned)i, (unsigned)j, (unsigned long)c->outPid);
                return false;
            }
        }
    }
    return true;
}

// 4000 random add/update/remove/reject operations. After EVERY one: the table
// matches the mirror, pids are unique, in range, and never renumbered; a
// rejected edit changed nothing; and process() only ever emits pids that are
// actually in the table.
void test_crud_invariant_stress(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    static MirrorRow mir[ChannelEngine::MAX_CHANNELS];
    size_t n = e.channelCount();
    for (size_t i = 0; i < n; i++) {
        snprintf(mir[i].tag, sizeof(mir[i].tag), "%s", e.channel(i)->name);
        mir[i].pid = e.channel(i)->outPid;
    }
    TEST_ASSERT_TRUE(assertMirror(e, mir, n, -1, "seed"));

    engRng = 0xC0FFEEu;
    const uint8_t frame[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0x11, 0x22, 0x33 };

    for (int step = 0; step < 4000; step++) {
        uint32_t roll = erand() % 100;

        if (roll < 35) {
            // add: sometimes with a hostile out-of-window pid, sometimes 0
            ChannelDef d = makeDef((uint8_t)(erand() % 49), (uint8_t)(1 + erand() % 16),
                                   true, (erand() & 1) != 0,
                                   0.25f, -40.0f, 10.0f, 2, true);
            d.sourceId = 0x202;
            snprintf(d.name, sizeof(d.name), "s%d", step);
            switch (erand() % 4) {
                case 0: d.outPid = 0; break;
                case 1: d.outPid = 0x202; break;                        // a real bus id
                case 2: d.outPid = CHANNEL_PID_BASE + 400; break;       // above the window
                default: d.outPid = CHANNEL_PID_BASE + (erand() % 256); break;
            }
            bool full = (n >= ChannelEngine::MAX_CHANNELS);
            bool ok   = e.addChannel(d);
            if (ok == full) {
                failfE("add step %d: returned %d with %u/%u channels", step,
                       (int)ok, (unsigned)n, (unsigned)ChannelEngine::MAX_CHANNELS);
                return;
            }
            if (ok) {
                snprintf(mir[n].tag, sizeof(mir[n].tag), "%s", d.name);
                mir[n].pid = e.channel(n)->outPid;
                n++;
            }
        } else if (roll < 70 && n > 0) {
            // tune: the client may even ask for a different pid -- it must not get it
            size_t     i = erand() % n;
            ChannelDef d = *e.channel(i);
            d.scale   = (float)((int32_t)(erand() % 2001) - 1000) / 8.0f;
            d.offset  = (float)((int32_t)(erand() % 2001) - 1000);
            d.clampLo = -600.0f;
            d.clampHi = 600.0f;
            d.enabled = (erand() & 1) != 0;
            d.outPid  = CHANNEL_PID_BASE + (erand() % 300);
            if (!e.updateChannel(i, d)) {
                failfE("update step %d: rejected a valid def at %u", step, (unsigned)i);
                return;
            }
        } else if (roll < 90 && n > 0) {
            size_t i = erand() % n;
            if (!e.removeChannel(i)) {
                failfE("remove step %d: refused a valid index %u", step, (unsigned)i);
                return;
            }
            for (size_t k = i + 1; k < n; k++) mir[k - 1] = mir[k];
            n--;
        } else if (n > 0) {
            // an edit the engine must refuse, leaving the channel byte-identical
            size_t     i      = erand() % n;
            ChannelDef before = *e.channel(i);
            ChannelDef bad    = before;
            switch (erand() % 5) {
                case 0: bad.bitLength = 0; break;
                case 1: bad.bitLength = 33; break;
                case 2: bad.scale  = (float)NAN; break;
                case 3: bad.outMul = (float)INFINITY; break;
                default: bad.startBit = 60; bad.bitLength = 16; break;   // ends past 64
            }
            if (e.updateChannel(i, bad)) {
                failfE("update step %d: accepted an invalid def at %u", step, (unsigned)i);
                return;
            }
            if (memcmp(&before, e.channel(i), sizeof(ChannelDef)) != 0) {
                failfE("update step %d: rejected edit still mutated slot %u", step,
                       (unsigned)i);
                return;
            }
            // out-of-range indices are refused the same way
            if (e.updateChannel(n, before) || e.removeChannel(n) ||
                e.updateChannel((size_t)-1, before) || e.removeChannel((size_t)-1)) {
                failfE("step %d: an out-of-range index was accepted", step);
                return;
            }
        }

        if (!assertMirror(e, mir, n, step, "crud")) return;

        // every emitted pid must belong to a channel that is actually there
        ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
        size_t nOut = e.process(0x202, frame, 8, out, ChannelEngine::MAX_CHANNELS);
        for (size_t k = 0; k < nOut; k++) {
            bool known = false;
            for (size_t i = 0; i < n; i++) {
                if (e.channel(i)->outPid == out[k].pid) { known = true; break; }
            }
            if (!known) {
                failfE("step %d: emitted pid %lu is not in the table", step,
                       (unsigned long)out[k].pid);
                return;
            }
        }
    }
    // the run has to actually have exercised both ends of the table
    TEST_ASSERT_TRUE(n > 0);
}

// MAX_CHANNELS is a hard wall for /api/channels "add". Fill it, prove the wall,
// and prove a freed slot is genuinely reusable (an owner who deletes a channel
// to make room must be able to add one).
void test_table_full_boundary(void) {
    ChannelEngine e;
    e.clear();

    for (size_t i = 0; i < ChannelEngine::MAX_CHANNELS; i++) {
        ChannelDef d = makeDef(0, 8, true, false, 1.0f, 0.0f, 1.0f, 1, false);
        d.outPid = 0;
        snprintf(d.name, sizeof(d.name), "c%u", (unsigned)i);
        TEST_ASSERT_TRUE(e.addChannel(d));
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)i, e.channel(i)->outPid);
    }
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS,
                             (uint32_t)e.channelCount());

    ChannelDef extra = makeDef(0, 8, true, false, 1.0f, 0.0f, 1.0f, 1, false);
    extra.outPid = 0;
    snprintf(extra.name, sizeof(extra.name), "overflow");
    TEST_ASSERT_FALSE(e.addChannel(extra));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS,
                             (uint32_t)e.channelCount());
    TEST_ASSERT_EQUAL_STRING("c31", e.channel(ChannelEngine::MAX_CHANNELS - 1)->name);

    // maxOut is honoured: 32 channels on one id with room for 4 emits 4, and the
    // channels past the cap are left WITHOUT a preview value rather than a wrong
    // one. (main.cpp always passes MAX_CHANNELS, so this cannot bite there -- it
    // is pinned so a future caller with a smaller buffer stays safe.)
    const uint8_t data[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    ChannelEngine::Out out[4];
    TEST_ASSERT_EQUAL_UINT32(4, (uint32_t)e.process(0x100, data, 8, out, 4));
    int64_t raw = 0;
    float   phys = 0.0f;
    for (size_t i = 0; i < 4; i++) TEST_ASSERT_TRUE(e.lastValue(i, raw, phys));
    TEST_ASSERT_FALSE(e.lastValue(4, raw, phys));

    // free a hole in the middle: the freed pid is what the next add gets, and no
    // surviving channel is renumbered
    const uint32_t holePid = e.channel(7)->outPid;
    uint32_t       keep[ChannelEngine::MAX_CHANNELS];
    size_t         nKeep = 0;
    for (size_t i = 0; i < e.channelCount(); i++) {
        if (i != 7) keep[nKeep++] = e.channel(i)->outPid;
    }
    TEST_ASSERT_TRUE(e.removeChannel(7));
    for (size_t i = 0; i < nKeep; i++) {
        TEST_ASSERT_EQUAL_UINT32(keep[i], e.channel(i)->outPid);
    }
    TEST_ASSERT_TRUE(e.addChannel(extra));
    TEST_ASSERT_EQUAL_UINT32(holePid, e.channel(e.channelCount() - 1)->outPid);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS,
                             (uint32_t)e.channelCount());
}

// The live preview reads lastValue(). A REJECTED edit must not blank it -- the
// owner types a bad scale, gets a 400, and the gauge they were watching has to
// keep reading. An ACCEPTED edit must blank it, because the stored value was
// computed with the formula that no longer applies.
void test_rejected_edit_preserves_live_value(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    const uint8_t d202[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0, 0, 0 };
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    e.process(0x202, d202, 8, out, ChannelEngine::MAX_CHANNELS);

    int64_t raw0 = 0, raw1 = 0;
    float   phys0 = 0.0f, phys1 = 0.0f;
    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw0, phys0));
    assertRaw(4000, raw0, "pre-edit rpm raw");

    static const int CASES = 4;
    for (int c = 0; c < CASES; c++) {
        ChannelDef bad = *e.channel(IX_RPM);
        if (c == 0) bad.outMul = (float)INFINITY;
        if (c == 1) bad.scale  = (float)NAN;
        if (c == 2) bad.bitLength = 33;
        if (c == 3) { bad.bigEndian = false; bad.startBit = 3; }   // LE, unaligned
        TEST_ASSERT_FALSE(e.updateChannel(IX_RPM, bad));
        TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw1, phys1));
        assertRaw(raw0, raw1, "rejected edit kept raw");
        TEST_ASSERT_TRUE(bitsEqualF(phys0, phys1));
    }

    // a rejected ADD is equally inert
    ChannelDef badAdd = makeDef(0, 33, true, false, 1.0f, 0.0f, 1.0f, 2, false);
    TEST_ASSERT_FALSE(e.addChannel(badAdd));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)IX_COUNT, (uint32_t)e.channelCount());
    TEST_ASSERT_TRUE(e.lastValue(IX_RPM, raw1, phys1));
    assertRaw(raw0, raw1, "rejected add kept raw");

    // ...and the accepted one does forget, so no stale physical value is shown
    // beside a formula that did not produce it
    ChannelDef good = *e.channel(IX_RPM);
    good.offset = 5.0f;
    TEST_ASSERT_TRUE(e.updateChannel(IX_RPM, good));
    TEST_ASSERT_FALSE(e.lastValue(IX_RPM, raw1, phys1));
}

// Every one of the 65536 raw steering values, against the doc equation with the
// firmware's +/-600 rail. The point of the clamp (I3 F7) is that the s16 output
// can never land on saturation, where RaceChrono would read a hard -3276.8 deg
// as if it were real -- so that is asserted for the whole domain, not samples.
void test_steering_clamp_whole_domain(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    ChannelDef reader = makeDef(0, 16, true, true, 1.0f, 0.0f, 1.0f, 4, true);
    int64_t    lo = 32767, hi = -32768;

    for (uint32_t v = 0; v <= 0xFFFF; v++) {
        uint8_t d[8];
        memset(d, 0, sizeof(d));
        d[0] = (uint8_t)(v >> 8);
        d[1] = (uint8_t)(v & 0xFF);

        ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
        size_t n = e.process(0x086, d, 8, out, ChannelEngine::MAX_CHANNELS);
        if (n != 1) { failfE("steering raw %lu emitted %u frames", (unsigned long)v, (unsigned)n); return; }

        // reference: (16000 - raw) * 0.1, railed at +/-600, transmitted x10
        double want = (16000.0 - (double)v) * 0.1;
        if (want < -600.0) want = -600.0;
        if (want >  600.0) want =  600.0;
        long long wantOut = llround(want * 10.0);

        int64_t got = 0;
        if (!ChannelEngine::extractRaw(out[0].data, out[0].dlc, reader, got)) {
            failfE("steering raw %lu: emitted frame unreadable", (unsigned long)v);
            return;
        }
        if (got != (int64_t)wantOut) {
            failfE("steering raw %lu: emitted %lld, doc equation says %lld",
                   (unsigned long)v, (long long)got, wantOut);
            return;
        }
        if (got <= -32768 || got >= 32767) {
            failfE("steering raw %lu saturated the s16 output at %lld -- the rail "
                   "is supposed to make that unreachable", (unsigned long)v,
                   (long long)got);
            return;
        }
        if (got < lo) lo = got;
        if (got > hi) hi = got;
    }
    // the rail is REACHED (otherwise this test proves nothing about clamping)
    assertRaw(-6000, lo, "steering domain low rail");
    assertRaw(6000,  hi, "steering domain high rail");
}

// -----------------------------------------------------------------------------
int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();

    RUN_TEST(test_rpm_idle);
    RUN_TEST(test_rpm_max);
    RUN_TEST(test_throttle);
    RUN_TEST(test_speed_positive);
    RUN_TEST(test_speed_negative_sign_extend);
    RUN_TEST(test_steering);
    RUN_TEST(test_brake_field);
    RUN_TEST(test_coolant);
    RUN_TEST(test_iat);
    RUN_TEST(test_wheel_speeds);
    RUN_TEST(test_multi_channel_order);
    RUN_TEST(test_dlc_guard);
    RUN_TEST(test_disabled_def);
    RUN_TEST(test_unknown_id);
    RUN_TEST(test_output_saturation);
    RUN_TEST(test_output_big_endian);
    RUN_TEST(test_output_nonfinite);
    RUN_TEST(test_clamp_semantics);
    RUN_TEST(test_last_value_lifecycle);
    RUN_TEST(test_seed_sanity);
    RUN_TEST(test_def_validity);
    RUN_TEST(test_name_truncation);
    RUN_TEST(test_extract_fuzz_big_endian);
    RUN_TEST(test_extract_aligned_little_endian_sweep);
    RUN_TEST(test_bytes_equals_bits);

    // hostile pass
    RUN_TEST(test_null_and_oversize_dlc);
    RUN_TEST(test_no_read_past_dlc);
    RUN_TEST(test_short_frame_preserves_last_value);
    RUN_TEST(test_rounding_ties_away_from_zero);
    RUN_TEST(test_synthetic_pid_range);
    RUN_TEST(test_sweep_all_seeded_channels);
    RUN_TEST(test_encode_read_back_round_trip);

    // I2: profile-facing hardening
    RUN_TEST(test_valid_def_rejects_nonfinite);
    RUN_TEST(test_add_channel_pid_uniqueness);

    // I3: live table editing, int64 raw, seed reset
    RUN_TEST(test_update_channel);
    RUN_TEST(test_remove_channel);
    RUN_TEST(test_add_channel_pid_range);
    RUN_TEST(test_last_value_is_64_bit);
    RUN_TEST(test_steering_clamp);
    RUN_TEST(test_seed_index_for_name);
    RUN_TEST(test_reset_to_seed_default);

    // I3 stage 3: hostile QA over the live-editing surface
    RUN_TEST(test_crud_invariant_stress);
    RUN_TEST(test_table_full_boundary);
    RUN_TEST(test_rejected_edit_preserves_live_value);
    RUN_TEST(test_steering_clamp_whole_domain);

    return UNITY_END();
}
