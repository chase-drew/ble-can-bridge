#include <unity.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <dirent.h>
#include "profile_codec.h"
#include "profile_seed.h"
#include "channel_engine.h"

// =============================================================================
// profile_codec native unit tests
// =============================================================================
// Profile files are HAND-EDITABLE, so every input here is treated as hostile:
// the codec must never crash, never write past a bound, and never silently
// change a formula. Two properties matter above all others:
//
//   1. A save/load cycle must not change what the device transmits. Not "close
//      enough" -- the emitted synthetic frames must be byte-identical, because
//      CAMPAIGN decision 8 promises the owner's tuning survives a reboot.
//   2. A broken file loses at most the broken channel, never the whole profile
//      and never the running configuration (that fallback lives in profiles.cpp;
//      here it is `ok` + nSkipped being truthful about what happened).
//
// Known, measured, deliberately pinned limitations (see test_float_* below):
// ArduinoJson's decimal->double conversion is not correctly rounded, so ~0.2 %
// of floats come back 1 ULP off. The WRITER is exact (%.9g + strtod recovers
// every float), the drift does not accumulate across saves, and it never
// changes an emitted byte -- all three asserted below rather than assumed.
// =============================================================================

void setUp(void) {}
void tearDown(void) {}

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------
static void failf(const char* fmt, ...) {
    char msg[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    TEST_FAIL_MESSAGE(msg);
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

static bool bitsEqual(float a, float b) {
    return memcmp(&a, &b, sizeof(float)) == 0;
}

// Distance in representable floats. Only meaningful for same-signed values,
// which is all the drift check needs (1 ULP never crosses zero here).
static long ulpDistance(float a, float b) {
    int32_t ia, ib;
    memcpy(&ia, &a, sizeof(ia));
    memcpy(&ib, &b, sizeof(ib));
    if ((ia < 0) != (ib < 0)) return 1L << 30;
    long d = (long)ia - (long)ib;
    return d < 0 ? -d : d;
}

// Every def the codec accepts must be usable by the engine, and no two may
// share a synthetic id (two channels on one id would emit contradictory frames
// under the same RaceChrono channel).
static void assertAcceptedDefsSane(const ChannelDef* defs, uint8_t n, const char* what) {
    for (uint8_t i = 0; i < n; i++) {
        if (!ChannelEngine::validDef(defs[i])) {
            failf("%s: accepted def %u fails validDef", what, (unsigned)i);
            return;
        }
        if (defs[i].name[sizeof(defs[i].name) - 1] != '\0' ||
            defs[i].unit[sizeof(defs[i].unit) - 1] != '\0') {
            failf("%s: def %u string not NUL-terminated", what, (unsigned)i);
            return;
        }
        for (uint8_t j = (uint8_t)(i + 1); j < n; j++) {
            if (defs[i].outPid == defs[j].outPid) {
                failf("%s: defs %u/%u share outPid %lu", what, (unsigned)i,
                      (unsigned)j, (unsigned long)defs[i].outPid);
                return;
            }
        }
    }
}

// The verified ND2 frames from the I1 suite, plus all-ones / all-zeros and an
// unmapped id. Decode equivalence is judged on these.
struct Fixture {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  dlc;
};
static const Fixture FIXTURES[] = {
    { 0x202, { 0x0C, 0x80, 0x1C, 0x20, 0x6E, 0, 0, 0 }, 8 },              // idle-ish
    { 0x202, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 8 },     // saturation
    { 0x202, { 0, 0, 0, 0, 0, 0, 0, 0 }, 8 },
    { 0x202, { 0x0C, 0x80, 0xF8, 0x30, 0x6E, 0, 0, 0 }, 8 },              // negative speed
    { 0x202, { 0x0C, 0x80, 0x1C, 0, 0, 0, 0, 0 }, 3 },                    // short frame
    { 0x086, { 0x3E, 0x80, 0, 0, 0, 0, 0, 0 }, 8 },                       // steering centre
    { 0x086, { 0x2B, 0x3C, 0, 0, 0, 0, 0, 0 }, 8 },
    { 0x086, { 0x51, 0xA4, 0, 0, 0, 0, 0, 0 }, 8 },
    { 0x078, { 0, 0, 0, 0x01, 0x90, 0, 0, 0 }, 8 },                       // brake raw 400
    { 0x078, { 0, 0, 0, 0x00, 0x98, 0, 0, 0 }, 8 },                       // brake baseline
    { 0x078, { 0, 0, 0, 0x0F, 0xFF, 0, 0, 0 }, 8 },                       // brake full
    { 0x420, { 0x49, 0, 0, 0, 0, 0, 0, 0 }, 8 },
    { 0x420, { 0, 0, 0, 0, 0, 0, 0, 0 }, 8 },                             // -40 C
    { 0x4FA, { 0, 0, 0, 0, 0x49, 0, 0, 0 }, 8 },
    { 0x215, { 0x43, 0x30, 0x27, 0x10, 0x43, 0x94, 0x26, 0xAC }, 8 },
    { 0x215, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 8 },
    { 0x100, { 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0 }, 8 },
    { 0x7FF, { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA }, 8 },     // unmapped
};
static const size_t NFIXTURES = sizeof(FIXTURES) / sizeof(FIXTURES[0]);

// Run both tables over every fixture and demand identical synthetic output --
// same count, same pids, same dlc, same bytes, same order. This is the
// assertion that actually protects the owner's tuning.
static void assertDecodeIdentical(const ChannelDef* a, const ChannelDef* b, size_t n,
                                  const char* what) {
    ChannelEngine ea, eb;
    ea.clear();
    eb.clear();
    for (size_t i = 0; i < n; i++) {
        TEST_ASSERT_TRUE(ea.addChannel(a[i]));
        TEST_ASSERT_TRUE(eb.addChannel(b[i]));
    }
    for (size_t k = 0; k < NFIXTURES; k++) {
        ChannelEngine::Out oa[ChannelEngine::MAX_CHANNELS];
        ChannelEngine::Out ob[ChannelEngine::MAX_CHANNELS];
        size_t na = ea.process(FIXTURES[k].id, FIXTURES[k].data, FIXTURES[k].dlc,
                               oa, ChannelEngine::MAX_CHANNELS);
        size_t nb = eb.process(FIXTURES[k].id, FIXTURES[k].data, FIXTURES[k].dlc,
                               ob, ChannelEngine::MAX_CHANNELS);
        if (na != nb) {
            failf("%s: fixture %zu emitted %zu vs %zu frames", what, k, na, nb);
            return;
        }
        for (size_t i = 0; i < na; i++) {
            if (oa[i].pid != ob[i].pid || oa[i].dlc != ob[i].dlc ||
                memcmp(oa[i].data, ob[i].data, 8) != 0) {
                failf("%s: fixture %zu frame %zu differs (pid %lu/%lu, "
                      "%02X%02X%02X%02X vs %02X%02X%02X%02X)",
                      what, k, i, (unsigned long)oa[i].pid, (unsigned long)ob[i].pid,
                      oa[i].data[0], oa[i].data[1], oa[i].data[2], oa[i].data[3],
                      ob[i].data[0], ob[i].data[1], ob[i].data[2], ob[i].data[3]);
                return;
            }
        }
    }
}

// The built-in seed, serialized. Rebuilt per test so nothing leaks between them.
static ChannelDef SEED[ChannelEngine::MAX_CHANNELS];
static size_t     SEED_N;
static char       GOOD[8192];
static size_t     GOOD_LEN;

static void buildSeedJson(void) {
    SEED_N = nd2SeedCount();
    for (size_t i = 0; i < SEED_N; i++) SEED[i] = nd2SeedChannel(i);
    GOOD_LEN = serializeProfile(nd2SeedMeta(), SEED, SEED_N, GOOD, sizeof(GOOD));
    TEST_ASSERT_TRUE(GOOD_LEN > 0);
    TEST_ASSERT_TRUE(GOOD_LEN + 1 < sizeof(GOOD));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)GOOD_LEN, (uint32_t)strlen(GOOD));
}

// =============================================================================
// 1. Round trip: the seed must survive save/load exactly
// =============================================================================
void test_round_trip_seed_fields_exact(void) {
    buildSeedJson();

    ProfileMeta m;
    ChannelDef  got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(GOOD, GOOD_LEN, m, got,
                                        ChannelEngine::MAX_CHANNELS);

    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nSkipped);
    TEST_ASSERT_FALSE(r.pidAutoAssigned);          // seed pids are explicit
    TEST_ASSERT_EQUAL_STRING(PROFILE_DEFAULT_NAME, m.name);
    TEST_ASSERT_EQUAL_UINT16(500, m.canBitrateKbps);
    TEST_ASSERT_TRUE(m.listenOnly);

    for (size_t i = 0; i < SEED_N; i++) {
        const ChannelDef& a = SEED[i];
        const ChannelDef& b = got[i];
        TEST_ASSERT_EQUAL_STRING(a.name, b.name);
        TEST_ASSERT_EQUAL_STRING(a.unit, b.unit);
        TEST_ASSERT_EQUAL_UINT32(a.sourceId,  b.sourceId);
        TEST_ASSERT_EQUAL_UINT32(a.outPid,    b.outPid);
        TEST_ASSERT_EQUAL_UINT8(a.startBit,   b.startBit);
        TEST_ASSERT_EQUAL_UINT8(a.bitLength,  b.bitLength);
        TEST_ASSERT_EQUAL_UINT8(a.outBytes,   b.outBytes);
        TEST_ASSERT_EQUAL_INT(a.enabled,   b.enabled);
        TEST_ASSERT_EQUAL_INT(a.bigEndian, b.bigEndian);
        TEST_ASSERT_EQUAL_INT(a.isSigned,  b.isSigned);
        TEST_ASSERT_EQUAL_INT(a.outSigned, b.outSigned);
        // Bit-exact, not "near": the verified equations are the product here.
        if (!bitsEqual(a.scale, b.scale) || !bitsEqual(a.offset, b.offset) ||
            !bitsEqual(a.clampLo, b.clampLo) || !bitsEqual(a.clampHi, b.clampHi) ||
            !bitsEqual(a.outMul, b.outMul)) {
            failf("seed def %zu (%s): float drift scale %.9g/%.9g offset %.9g/%.9g "
                  "outMul %.9g/%.9g", i, a.name, (double)a.scale, (double)b.scale,
                  (double)a.offset, (double)b.offset, (double)a.outMul, (double)b.outMul);
            return;
        }
    }
    assertAcceptedDefsSane(got, r.nChannels, "seed round trip");
}

// The gold assertion: the reloaded table transmits exactly what the seed does.
void test_round_trip_decode_equivalence(void) {
    buildSeedJson();
    ProfileMeta m;
    ChannelDef  got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(GOOD, GOOD_LEN, m, got,
                                        ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r.nChannels);
    assertDecodeIdentical(SEED, got, SEED_N, "seed decode equivalence");
}

// Saving what was loaded must reproduce the same file, forever. A codec that is
// not a fixed point erodes the profile a little on every save.
void test_round_trip_is_a_fixed_point(void) {
    buildSeedJson();

    static char cur[sizeof(GOOD)];
    memcpy(cur, GOOD, GOOD_LEN + 1);
    size_t curLen = GOOD_LEN;

    for (int gen = 0; gen < 5; gen++) {
        ProfileMeta m;
        ChannelDef  defs[ChannelEngine::MAX_CHANNELS];
        ProfileParseResult r = parseProfile(cur, curLen, m, defs,
                                            ChannelEngine::MAX_CHANNELS);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r.nChannels);

        static char next[sizeof(GOOD)];
        size_t nextLen = serializeProfile(m, defs, r.nChannels, next, sizeof(next));
        if (nextLen != curLen || memcmp(next, cur, nextLen) != 0) {
            failf("generation %d drifted: %zu bytes vs %zu", gen, nextLen, curLen);
            return;
        }
        memcpy(cur, next, nextLen + 1);
        curLen = nextLen;
    }
    TEST_ASSERT_EQUAL_UINT32((uint32_t)GOOD_LEN, (uint32_t)curLen);
    TEST_ASSERT_EQUAL_STRING(GOOD, cur);
}

// -----------------------------------------------------------------------------
// A random VALID def with realistic magnitudes (1e-4..1e4 scales), which is the
// range a tuned channel actually lives in.
// -----------------------------------------------------------------------------
static ChannelDef randomValidDef(size_t index) {
    static const uint32_t IDS[] = { 0x202, 0x086, 0x078, 0x420, 0x4FA, 0x215, 0x100 };
    for (int attempt = 0; attempt < 64; attempt++) {
        ChannelDef d;
        memset(&d, 0, sizeof(d));
        snprintf(d.name, sizeof(d.name), "ch%u", (unsigned)(xorshift32() % 10000));
        snprintf(d.unit, sizeof(d.unit), "u%u", (unsigned)(xorshift32() % 100));
        d.enabled   = (xorshift32() & 3) != 0;
        d.sourceId  = IDS[xorshift32() % (sizeof(IDS) / sizeof(IDS[0]))];
        d.startBit  = (uint8_t)(xorshift32() % 56);
        uint8_t room = (uint8_t)(64 - d.startBit);
        if (room > 32) room = 32;
        d.bitLength = (uint8_t)(1 + xorshift32() % room);
        d.bigEndian = (xorshift32() & 7) != 0;                 // mostly BE
        if (!d.bigEndian) {                                    // LE must be aligned
            d.startBit  = (uint8_t)((d.startBit / 8) * 8);
            d.bitLength = (uint8_t)(8 * (1 + xorshift32() % 4));
            if ((uint16_t)d.startBit + d.bitLength > 64) d.startBit = 0;
        }
        d.isSigned  = (xorshift32() & 1) != 0;

        double mant = (double)(xorshift32() >> 8) / 16777216.0 * 9.0 + 1.0;
        int    ex   = -4 + (int)(xorshift32() % 9);
        d.scale  = (float)(mant * pow(10.0, ex) * ((xorshift32() & 1) ? 1.0 : -1.0));
        mant = (double)(xorshift32() >> 8) / 16777216.0 * 9.0 + 1.0;
        d.offset = (float)(mant * pow(10.0, -2 + (int)(xorshift32() % 6)) *
                           ((xorshift32() & 1) ? 1.0 : -1.0));
        if (xorshift32() & 1) { d.clampLo = 0.0f; d.clampHi = 100.0f; }
        d.outMul    = (float)(1 + xorshift32() % 100);
        d.outBytes  = (uint8_t)(1 + xorshift32() % 4);
        d.outSigned = (xorshift32() & 1) != 0;
        d.outPid    = CHANNEL_PID_BASE + (uint32_t)index;
        if (ChannelEngine::validDef(d)) return d;
    }
    return nd2SeedChannel(0);
}

// The property that matters: a save/load cycle never changes what is
// transmitted, never loses a channel, and never touches a non-float field.
// Float fields may land 1 ULP off (ArduinoJson's parser, measured ~0.2 % of
// values) -- bounded and asserted here, never unbounded.
void test_round_trip_decode_invariant_fuzz(void) {
    rngState = 0x50F1A57Eu;
    long drifted = 0, checked = 0;

    for (int iter = 0; iter < 700; iter++) {
        size_t n = 1 + xorshift32() % 8;
        ChannelDef in[8];
        for (size_t i = 0; i < n; i++) in[i] = randomValidDef(i);

        static char buf[16384];
        size_t need = serializeProfile(nd2SeedMeta(), in, n, buf, sizeof(buf));
        TEST_ASSERT_TRUE(need > 0 && need + 1 < sizeof(buf));

        ProfileMeta m;
        ChannelDef  out[8];
        ProfileParseResult r = parseProfile(buf, need, m, out, n);
        if (!r.ok || r.nChannels != n || r.nSkipped != 0) {
            failf("iter %d: reload lost defs (ok=%d n=%u want %zu skip=%u)",
                  iter, (int)r.ok, (unsigned)r.nChannels, n, (unsigned)r.nSkipped);
            return;
        }

        for (size_t i = 0; i < n; i++) {
            checked++;
            // integers, bools and strings: exact, no tolerance whatsoever
            TEST_ASSERT_EQUAL_UINT32(in[i].sourceId, out[i].sourceId);
            TEST_ASSERT_EQUAL_UINT32(in[i].outPid,   out[i].outPid);
            TEST_ASSERT_EQUAL_UINT8(in[i].startBit,  out[i].startBit);
            TEST_ASSERT_EQUAL_UINT8(in[i].bitLength, out[i].bitLength);
            TEST_ASSERT_EQUAL_UINT8(in[i].outBytes,  out[i].outBytes);
            TEST_ASSERT_EQUAL_INT(in[i].enabled,   out[i].enabled);
            TEST_ASSERT_EQUAL_INT(in[i].bigEndian, out[i].bigEndian);
            TEST_ASSERT_EQUAL_INT(in[i].isSigned,  out[i].isSigned);
            TEST_ASSERT_EQUAL_INT(in[i].outSigned, out[i].outSigned);
            TEST_ASSERT_EQUAL_STRING(in[i].name, out[i].name);
            TEST_ASSERT_EQUAL_STRING(in[i].unit, out[i].unit);

            const float af[5] = { in[i].scale,  in[i].offset,  in[i].clampLo,
                                  in[i].clampHi, in[i].outMul };
            const float bf[5] = { out[i].scale, out[i].offset, out[i].clampLo,
                                  out[i].clampHi, out[i].outMul };
            for (int f = 0; f < 5; f++) {
                if (bitsEqual(af[f], bf[f])) continue;
                long ulps = ulpDistance(af[f], bf[f]);
                if (ulps > 1) {
                    failf("iter %d def %zu field %d: %.9g -> %.9g is %ld ULP off",
                          iter, i, f, (double)af[f], (double)bf[f], ulps);
                    return;
                }
                drifted++;
            }
        }
        assertAcceptedDefsSane(out, r.nChannels, "fuzz round trip");
        assertDecodeIdentical(in, out, n, "fuzz decode equivalence");
    }
    printf("      [%ld float fields >0 ULP out of %ld defs; 0 emitted-byte diffs]\n",
           drifted, checked);
}

// =============================================================================
// 2. Float text precision -- the writer must be lossless
// =============================================================================
// %.9g is the precision at which a float round-trips exactly. Proven here
// against strtod, which isolates the writer from ArduinoJson's parser: if this
// passes and a value still drifts, the parser owns the drift.
void test_float_writer_text_is_lossless(void) {
    rngState = 0x9E3779B9u;
    long tested = 0;
    for (int i = 0; i < 30000; i++) {
        uint32_t bits = xorshift32();
        float f;
        memcpy(&f, &bits, sizeof(f));
        if (!(f == f) || f > FLT_MAX || f < -FLT_MAX) continue;   // skip NaN/Inf

        char txt[64];
        snprintf(txt, sizeof(txt), "%.9g", (double)f);
        float back = (float)strtod(txt, 0);
        if (!bitsEqual(f, back)) {
            failf("%.9g does not survive its own text '%s' (got %.9g)",
                  (double)f, txt, (double)back);
            return;
        }
        tested++;
    }
    TEST_ASSERT_TRUE(tested > 20000);
}

// Every constant in the verified table, plus plausible hand-tuned values, must
// round-trip bit-exact through the real codec. These are the numbers the owner
// will actually type; the fuzz above covers the rest.
void test_float_round_trip_named_values(void) {
    static const float VALS[] = {
        0.25f, 0.4f, 1.0f / 360, -0.1f, 1600.0f, -38.5f, 1.0f / 2.56f,
        -156.0f / 2.56f, -40.0f, -10000.0f / 360, 100.0f, 10.0f, 1.0f, 0.0f,
        1.0f / 3, 0.1f, 0.01f, 0.001f, 123.456f, -273.15f, 3.5e6f, 1e-6f,
        6.28318531f, 0.00390625f, 2.54f, 9.80665f, 1e7f, 1e-7f, 1e20f, 1e-20f,
        3.0e38f, 1.1754944e-38f, 65535.0f, -32768.0f
    };
    for (size_t i = 0; i < sizeof(VALS) / sizeof(VALS[0]); i++) {
        ChannelDef d = nd2SeedChannel(0);
        d.scale  = VALS[i];
        d.offset = VALS[i];
        d.outMul = VALS[i] == 0.0f ? 1.0f : VALS[i];

        char buf[1024];
        size_t need = serializeProfile(nd2SeedMeta(), &d, 1, buf, sizeof(buf));
        ProfileMeta m;
        ChannelDef  got[2];
        ProfileParseResult r = parseProfile(buf, need, m, got, 2);
        if (!r.ok || r.nChannels != 1) {
            failf("value %.9g: reload failed (ok=%d n=%u)", (double)VALS[i],
                  (int)r.ok, (unsigned)r.nChannels);
            return;
        }
        if (!bitsEqual(d.scale, got[0].scale) || !bitsEqual(d.offset, got[0].offset) ||
            !bitsEqual(d.outMul, got[0].outMul)) {
            failf("value %.9g drifted to %.9g", (double)VALS[i], (double)got[0].scale);
            return;
        }
    }

    // Negative zero is the one value that does not come back bit-identical:
    // "-0" reloads as +0. Numerically identical (the engine only ever multiplies
    // and adds), so the emitted frames are unchanged -- asserted, not assumed.
    ChannelDef negZero = nd2SeedChannel(0);
    negZero.offset = -0.0f;
    ChannelDef posZero = negZero;
    posZero.offset = 0.0f;
    char buf[1024];
    size_t need = serializeProfile(nd2SeedMeta(), &negZero, 1, buf, sizeof(buf));
    ProfileMeta m;
    ChannelDef  got[2];
    ProfileParseResult r = parseProfile(buf, need, m, got, 2);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(got[0].offset == negZero.offset);        // -0.0 == 0.0
    assertDecodeIdentical(&posZero, got, 1, "negative zero");
}

// Boundary documentation, not aspiration: %.9g of FLT_MAX rounds UP past
// FLT_MAX, so a def carrying it is skipped on reload (counted, never silently
// corrupted, never crashing). Anything below ~3.4028234e38 survives. I3's UI
// should bound numeric input long before this matters.
void test_float_extreme_magnitude_boundary(void) {
    // I3 (§F10) FIXED the last row: %.9g of FLT_MAX prints 3.40282347e+38,
    // fractionally ABOVE FLT_MAX, so the I2 reader skipped a channel that this
    // very writer had just produced -- silent data loss at the rail. The reader
    // now clamps anything within 1e-7 relative onto the rail; genuinely
    // out-of-range magnitudes (3.5e38) still skip the channel.
    static const struct { float v; bool survives; } CASES[] = {
        { 1e37f,          true  },
        { 3.0e38f,        true  },
        { 3.40282e38f,    true  },
        { 3.402823e38f,   true  },
        { FLT_MAX,        true  },      // the rail itself now round-trips
        { -FLT_MAX,       true  },      // and on the negative side
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        ChannelDef d = nd2SeedChannel(0);
        d.scale = CASES[i].v;
        char buf[1024];
        size_t need = serializeProfile(nd2SeedMeta(), &d, 1, buf, sizeof(buf));
        ProfileMeta m;
        ChannelDef  got[2];
        ProfileParseResult r = parseProfile(buf, need, m, got, 2);
        TEST_ASSERT_TRUE(r.ok);                       // the FILE is always valid
        if (CASES[i].survives) {
            if (r.nChannels != 1 || !bitsEqual(d.scale, got[0].scale)) {
                failf("%.9g should survive reload (n=%u)", (double)CASES[i].v,
                      (unsigned)r.nChannels);
                return;
            }
        } else {
            TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
            TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nSkipped);
        }
    }

    // Both sides of the tolerance line, driven from raw JSON text (these
    // magnitudes have no float literal -- 3.5e38f would itself be +Inf).
    static const struct { const char* text; bool survives; } EDGE[] = {
        { "3.40282347e+38",  true  },   // exactly what our writer emits for FLT_MAX
        { "-3.40282347e+38", true  },
        { "3.4028236e+38",   true  },   // inside 1e-7 relative
        { "-3.4028236e+38",  true  },
        { "3.5e38",          false },   // genuinely out of range -> skipped
        { "-3.5e38",         false },
        { "1e39",            false },
        { "1e400",           false },   // parses to Inf -> skipped, never crashes
    };
    for (size_t i = 0; i < sizeof(EDGE) / sizeof(EDGE[0]); i++) {
        char json[192];
        snprintf(json, sizeof(json),
                 "{\"channels\":[{\"sourceId\":514,\"bitLength\":16,\"scale\":%s}]}",
                 EDGE[i].text);
        ProfileMeta em;
        ChannelDef  eg[2];
        ProfileParseResult er = parseProfile(json, strlen(json), em, eg, 2);
        TEST_ASSERT_TRUE(er.ok);
        uint8_t wantN = EDGE[i].survives ? 1 : 0;
        if (er.nChannels != wantN) {
            failf("scale %s: nChannels %u, expected %u",
                  EDGE[i].text, (unsigned)er.nChannels, (unsigned)wantN);
            return;
        }
        if (EDGE[i].survives) {
            // Clamped ONTO the rail, never past it -- the value stays finite
            // and validDef-clean.
            float want = (EDGE[i].text[0] == '-') ? -FLT_MAX : FLT_MAX;
            if (fabs((double)eg[0].scale) > (double)FLT_MAX ||
                (fabs((double)eg[0].scale - (double)want) >
                 (double)FLT_MAX * 1e-6)) {
                failf("scale %s: got %.9g, expected ~%.9g",
                      EDGE[i].text, (double)eg[0].scale, (double)want);
                return;
            }
            TEST_ASSERT_TRUE(ChannelEngine::validDef(eg[0]));
        }
    }

    // A non-finite float can never reach the file: validDef rejects such defs,
    // and the writer emits 0 rather than the JSON-illegal "nan"/"inf".
    ChannelDef bad = nd2SeedChannel(0);
    bad.scale = (float)NAN;
    TEST_ASSERT_FALSE(ChannelEngine::validDef(bad));
    char buf[1024];
    size_t need = serializeProfile(nd2SeedMeta(), &bad, 1, buf, sizeof(buf));
    TEST_ASSERT_TRUE(need > 0);
    TEST_ASSERT_NULL(strstr(buf, "nan"));
    TEST_ASSERT_NULL(strstr(buf, "inf"));
    ProfileMeta m;
    ChannelDef  got[2];
    ProfileParseResult r = parseProfile(buf, need, m, got, 2);
    TEST_ASSERT_TRUE(r.ok);                            // still parseable JSON
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(bitsEqual(0.0f, got[0].scale));
}

// =============================================================================
// 3. Serializer bounds -- a small buffer must truncate, never overflow
// =============================================================================
void test_serialize_bounds_and_truncation(void) {
    buildSeedJson();

    static char buf[9000];
    for (size_t cap = 0; cap <= GOOD_LEN + 2; cap++) {
        memset(buf, 0x5A, sizeof(buf));
        size_t need = serializeProfile(nd2SeedMeta(), SEED, SEED_N, buf, cap);

        // The needed length never depends on the buffer offered.
        if (need != GOOD_LEN) {
            failf("cap %zu: needed %zu, expected %zu", cap, need, GOOD_LEN);
            return;
        }
        // Nothing outside the promised cap is touched.
        for (size_t i = cap; i < sizeof(buf); i++) {
            if ((unsigned char)buf[i] != 0x5A) {
                failf("cap %zu: wrote past the buffer at offset %zu", cap, i);
                return;
            }
        }
        if (cap == 0) continue;                        // nothing may be written at all
        // Always NUL-terminated, always a prefix of the full document, always
        // filled as far as it fits.
        size_t want = GOOD_LEN < cap - 1 ? GOOD_LEN : cap - 1;
        if (strlen(buf) != want) {
            failf("cap %zu: strlen %zu, expected %zu", cap, strlen(buf), want);
            return;
        }
        if (memcmp(buf, GOOD, want) != 0) {
            failf("cap %zu: truncated text is not a prefix of the document", cap);
            return;
        }
    }

    // A truncated document must not parse as a valid profile (better a clean
    // fallback than half a channel table).
    memset(buf, 0, sizeof(buf));
    serializeProfile(nd2SeedMeta(), SEED, SEED_N, buf, GOOD_LEN / 2);
    ProfileMeta m;
    ChannelDef  got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(buf, strlen(buf), m, got,
                                        ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_FALSE(r.ok);
}

void test_serialize_degenerate_arguments(void) {
    ProfileMeta meta = nd2SeedMeta();

    // Measure-only mode is the documented way to size a buffer.
    size_t need = serializeProfile(meta, SEED, nd2SeedCount(), 0, 0);
    TEST_ASSERT_TRUE(need > 0);

    // No defs: still a valid, parseable, channel-less profile.
    char buf[512];
    size_t n0 = serializeProfile(meta, 0, 5, buf, sizeof(buf));      // null + nonzero n
    TEST_ASSERT_TRUE(n0 > 0);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)n0, (uint32_t)strlen(buf));
    ProfileMeta m;
    ChannelDef  got[4];
    ProfileParseResult r = parseProfile(buf, n0, m, got, 4);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT16(500, m.canBitrateKbps);

    // More defs than the table can hold: clamped to MAX_CHANNELS, no overrun.
    static ChannelDef many[ChannelEngine::MAX_CHANNELS];
    for (size_t i = 0; i < ChannelEngine::MAX_CHANNELS; i++) {
        many[i] = nd2SeedChannel(i % nd2SeedCount());
        many[i].outPid = CHANNEL_PID_BASE + (uint32_t)i;
    }
    static char big[32768];
    size_t clamped = serializeProfile(meta, many, ChannelEngine::MAX_CHANNELS + 99,
                                      big, sizeof(big));
    size_t exact   = serializeProfile(meta, many, ChannelEngine::MAX_CHANNELS, 0, 0);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)exact, (uint32_t)clamped);
    TEST_ASSERT_TRUE(clamped + 1 < sizeof(big));

    // ...and a full 32-channel profile still fits the 16 KB read cap that
    // profiles.cpp enforces (MAX_JSON), with room to spare.
    TEST_ASSERT_TRUE(clamped + 1 < 16 * 1024);
    ProfileMeta m2;
    static ChannelDef out32[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r2 = parseProfile(big, clamped, m2, out32,
                                         ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r2.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS,
                             (uint32_t)r2.nChannels);
    assertAcceptedDefsSane(out32, r2.nChannels, "32-channel profile");
}

// =============================================================================
// 4. Synthetic PID assignment
// =============================================================================
void test_outpid_assignment_and_stability(void) {
    ProfileMeta m;
    ChannelDef  got[8];

    // absent -> deterministic base+k, in definition order
    const char* absent =
        "{\"channels\":["
        "{\"sourceId\":514,\"bitLength\":16},"
        "{\"sourceId\":514,\"bitLength\":8,\"startBit\":32},"
        "{\"sourceId\":134,\"bitLength\":16}]}";
    ProfileParseResult r = parseProfile(absent, strlen(absent), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(r.pidAutoAssigned);
    for (uint32_t i = 0; i < 3; i++) {
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + i, got[i].outPid);
    }

    // explicit pids survive verbatim -- an owner's RaceChrono mapping must not
    // move because the file was reloaded (CAMPAIGN decision 8)
    const char* explicitPids =
        "{\"channels\":["
        "{\"sourceId\":514,\"bitLength\":16,\"outPid\":520093703},"
        "{\"sourceId\":514,\"bitLength\":8,\"startBit\":32,\"outPid\":\"0x1F000002\"}]}";
    r = parseProfile(explicitPids, strlen(explicitPids), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)r.nChannels);
    TEST_ASSERT_FALSE(r.pidAutoAssigned);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 7, got[0].outPid);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 2, got[1].outPid);

    // duplicate -> the FIRST keeps the id, the later one is re-homed to the
    // lowest free slot. Never dropped: losing a channel is worse than moving it.
    const char* dup =
        "{\"channels\":["
        "{\"sourceId\":514,\"bitLength\":16,\"outPid\":520093697},"
        "{\"sourceId\":514,\"bitLength\":8,\"startBit\":32,\"outPid\":520093697},"
        "{\"sourceId\":134,\"bitLength\":16,\"outPid\":520093697}]}";
    r = parseProfile(dup, strlen(dup), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(r.pidAutoAssigned);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 1, got[0].outPid);   // untouched
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 0, got[1].outPid);   // lowest free
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + 2, got[2].outPid);
    assertAcceptedDefsSane(got, r.nChannels, "duplicate pids");

    // 0 and unreadable both mean "assign one for me"
    const char* zeroish =
        "{\"channels\":["
        "{\"sourceId\":514,\"bitLength\":16,\"outPid\":0},"
        "{\"sourceId\":514,\"bitLength\":8,\"startBit\":32,\"outPid\":\"nope\"},"
        "{\"sourceId\":514,\"bitLength\":8,\"startBit\":40,\"outPid\":null}]}";
    r = parseProfile(zeroish, strlen(zeroish), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(r.pidAutoAssigned);
    for (uint32_t i = 0; i < 3; i++) {
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + i, got[i].outPid);
    }

    // I3 (§F10) TIGHTENED this: a hand-written pid outside the reserved
    // synthetic window used to be honoured verbatim, which let a synthetic
    // frame wear a real bus id and mix decoded values into RaceChrono's raw
    // channel for that id. It is now treated as absent -- the channel's real
    // data is kept, only the machine-assigned identity is corrected.
    static const uint32_t OFF_RANGE[] = {
        1000,                        // a real 11-bit-ish id
        514,                         // 0x202 -- literally one of our source ids
        CHANNEL_PID_BASE - 1,        // just below the window
        CHANNEL_PID_BASE + 256,      // just above the window
        0xFFFFFFFFUL,
    };
    for (size_t i = 0; i < sizeof(OFF_RANGE) / sizeof(OFF_RANGE[0]); i++) {
        char json[128];
        snprintf(json, sizeof(json),
                 "{\"channels\":[{\"sourceId\":514,\"bitLength\":16,\"outPid\":%lu}]}",
                 (unsigned long)OFF_RANGE[i]);
        r = parseProfile(json, strlen(json), m, got, 8);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        if (got[0].outPid != CHANNEL_PID_BASE || !r.pidAutoAssigned) {
            failf("outPid %lu should have been re-homed, got %lu (auto=%d)",
                  (unsigned long)OFF_RANGE[i], (unsigned long)got[0].outPid,
                  (int)r.pidAutoAssigned);
            return;
        }
    }

    // ...and the other side of that line: both ends of the window are still
    // honoured verbatim, so an explicitly-pinned profile round-trips unchanged.
    static const uint32_t IN_RANGE[] = {
        CHANNEL_PID_BASE, CHANNEL_PID_BASE + 7, CHANNEL_PID_BASE + 255,
    };
    for (size_t i = 0; i < sizeof(IN_RANGE) / sizeof(IN_RANGE[0]); i++) {
        char json[128];
        snprintf(json, sizeof(json),
                 "{\"channels\":[{\"sourceId\":514,\"bitLength\":16,\"outPid\":%lu}]}",
                 (unsigned long)IN_RANGE[i]);
        r = parseProfile(json, strlen(json), m, got, 8);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        TEST_ASSERT_EQUAL_UINT32(IN_RANGE[i], got[0].outPid);
        TEST_ASSERT_FALSE(r.pidAutoAssigned);
    }
}

// =============================================================================
// 5. Documented defaults
// =============================================================================
void test_channel_defaults_minimal(void) {
    const char* json = "{\"channels\":[{\"sourceId\":514,\"bitLength\":16}]}";
    ProfileMeta m;
    ChannelDef  got[2];
    ProfileParseResult r = parseProfile(json, strlen(json), m, got, 2);

    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(514, got[0].sourceId);
    TEST_ASSERT_EQUAL_UINT8(16, got[0].bitLength);
    TEST_ASSERT_EQUAL_UINT8(0,  got[0].startBit);
    TEST_ASSERT_EQUAL_UINT8(2,  got[0].outBytes);
    TEST_ASSERT_TRUE(got[0].enabled);
    TEST_ASSERT_TRUE(got[0].bigEndian);
    TEST_ASSERT_FALSE(got[0].isSigned);
    TEST_ASSERT_FALSE(got[0].outSigned);
    TEST_ASSERT_TRUE(bitsEqual(1.0f, got[0].scale));
    TEST_ASSERT_TRUE(bitsEqual(0.0f, got[0].offset));
    TEST_ASSERT_TRUE(bitsEqual(0.0f, got[0].clampLo));
    TEST_ASSERT_TRUE(bitsEqual(0.0f, got[0].clampHi));
    TEST_ASSERT_TRUE(bitsEqual(1.0f, got[0].outMul));
    TEST_ASSERT_EQUAL_STRING("", got[0].name);
    TEST_ASSERT_EQUAL_STRING("", got[0].unit);
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE, got[0].outPid);

    // An explicit JSON null is the same as absent, for every optional field.
    const char* nulls =
        "{\"channels\":[{\"sourceId\":514,\"bitLength\":16,\"scale\":null,"
        "\"offset\":null,\"outMul\":null,\"clampLo\":null,\"clampHi\":null,"
        "\"startBit\":null,\"outBytes\":null,\"enabled\":null,\"bigEndian\":null,"
        "\"signed\":null,\"outSigned\":null,\"name\":null,\"unit\":null}]}";
    r = parseProfile(nulls, strlen(nulls), m, got, 2);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_TRUE(bitsEqual(1.0f, got[0].scale));
    TEST_ASSERT_EQUAL_UINT8(2, got[0].outBytes);
    TEST_ASSERT_TRUE(got[0].enabled);
    TEST_ASSERT_EQUAL_STRING("", got[0].name);
}

void test_meta_defaults_and_tolerance(void) {
    ProfileMeta m;
    ChannelDef  got[2];

    // Safety defaults: listen-only ON, 500 kbps, at every layer.
    ProfileParseResult r = parseProfile("{}", 2, m, got, 2);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_TRUE(m.listenOnly);
    TEST_ASSERT_EQUAL_UINT16(500, m.canBitrateKbps);
    TEST_ASSERT_EQUAL_STRING("", m.name);

    struct MetaCase {
        const char* json;
        uint16_t    kbps;
        bool        listenOnly;
        const char* name;
    };
    static const MetaCase CASES[] = {
        { "{\"canBitrate\":250}",              250, true,  "" },
        { "{\"canBitrate\":\"250\"}",          250, true,  "" },   // string number ok
        { "{\"canBitrate\":250.7}",            250, true,  "" },   // truncated
        { "{\"canBitrate\":0}",                500, true,  "" },   // out of range -> default
        { "{\"canBitrate\":999999}",           500, true,  "" },
        { "{\"canBitrate\":\"abc\"}",          500, true,  "" },
        { "{\"listenOnly\":false}",            500, false, "" },
        { "{\"listenOnly\":0}",                500, false, "" },
        { "{\"listenOnly\":1}",                500, true,  "" },
        { "{\"listenOnly\":\"no\"}",           500, true,  "" },   // unparseable -> safe
        { "{\"name\":\"my_car-2\"}",           500, true,  "my_car-2" },
        { "{\"name\":\"../../etc/passwd\"}",   500, true,  "etcpasswd" },
        { "{\"name\":\"\"}",                   500, true,  "" },
        { "{\"name\":42}",                     500, true,  "" },
        { "{\"zzz\":[1,{\"a\":2}],\"n\":1}",   500, true,  "" },   // unknown keys ignored
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        r = parseProfile(CASES[i].json, strlen(CASES[i].json), m, got, 2);
        if (!r.ok) { failf("meta case %zu (%s): !ok", i, CASES[i].json); return; }
        if (m.canBitrateKbps != CASES[i].kbps || m.listenOnly != CASES[i].listenOnly ||
            strcmp(m.name, CASES[i].name) != 0) {
            failf("meta case %zu (%s): got {%u, %d, '%s'}", i, CASES[i].json,
                  (unsigned)m.canBitrateKbps, (int)m.listenOnly, m.name);
            return;
        }
    }

    // A 40-character name in the file is truncated, not overflowed.
    const char* longName =
        "{\"name\":\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\"}";
    r = parseProfile(longName, strlen(longName), m, got, 2);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(sizeof(m.name) - 1, (uint32_t)strlen(m.name));
}

// =============================================================================
// 6. Garbage battery -- expectations verified against the schema, not invented
// =============================================================================
struct GarbageCase {
    const char* label;
    const char* json;
    bool        ok;
    uint8_t     nChannels;
    uint8_t     nSkipped;
};

#define CH_BASE "{\"sourceId\":514,\"bitLength\":16"

void test_garbage_battery(void) {
    static const GarbageCase CASES[] = {
        // shape
        { "empty",            "",                       false, 0, 0 },
        { "open brace",       "{",                      false, 0, 0 },
        { "not json",         "not json",               false, 0, 0 },
        { "array top level",  "[]",                     false, 0, 0 },
        { "null literal",     "null",                   false, 0, 0 },
        { "number top level", "42",                     false, 0, 0 },
        { "empty object",     "{}",                     true,  0, 0 },
        { "channels 42",      "{\"channels\":42}",      false, 0, 0 },
        { "channels object",  "{\"channels\":{}}",      false, 0, 0 },
        { "channels string",  "{\"channels\":\"x\"}",   false, 0, 0 },
        { "channels empty",   "{\"channels\":[]}",      true,  0, 0 },
        { "channels null",    "{\"channels\":null}",    true,  0, 0 },
        // JSON has no NaN/Infinity: the whole file is corrupt, and profiles.cpp
        // falls back to the built-in seed while KEEPING the file as evidence.
        { "NaN literal",      "{\"channels\":[" CH_BASE ",\"scale\":NaN}]}",      false, 0, 0 },
        { "Infinity literal", "{\"channels\":[" CH_BASE ",\"scale\":Infinity}]}", false, 0, 0 },
        // entries that are not objects
        { "non-object entries", "{\"channels\":[42,\"x\",null,[],true]}", true, 0, 5 },
        // required fields
        { "no sourceId",      "{\"channels\":[{\"bitLength\":16}]}",        true, 0, 1 },
        { "no bitLength",     "{\"channels\":[{\"sourceId\":514}]}",        true, 0, 1 },
        { "bitLength 0",      "{\"channels\":[" CH_BASE ",\"bitLength\":0}]}",  true, 0, 1 },
        { "bitLength 33",     "{\"channels\":[{\"sourceId\":514,\"bitLength\":33}]}", true, 0, 1 },
        // extraction ranges
        { "startBit 56+16",   "{\"channels\":[" CH_BASE ",\"startBit\":56}]}",  true, 0, 1 },
        { "startBit 64",      "{\"channels\":[" CH_BASE ",\"startBit\":64}]}",  true, 0, 1 },
        { "startBit -1",      "{\"channels\":[" CH_BASE ",\"startBit\":-1}]}",  true, 0, 1 },
        { "outBytes 0",       "{\"channels\":[" CH_BASE ",\"outBytes\":0}]}",   true, 0, 1 },
        { "outBytes 5",       "{\"channels\":[" CH_BASE ",\"outBytes\":5}]}",   true, 0, 1 },
        { "LE unaligned bit", "{\"channels\":[" CH_BASE ",\"bigEndian\":false,\"startBit\":4}]}", true, 0, 1 },
        { "LE unaligned len", "{\"channels\":[" CH_BASE ",\"bigEndian\":false,\"bitLength\":12}]}", true, 0, 1 },
        { "LE aligned ok",    "{\"channels\":[" CH_BASE ",\"bigEndian\":false}]}", true, 1, 0 },
        // floats
        { "scale 1e999",      "{\"channels\":[" CH_BASE ",\"scale\":1e999}]}",  true, 0, 1 },
        { "scale -1e999",     "{\"channels\":[" CH_BASE ",\"scale\":-1e999}]}", true, 0, 1 },
        { "scale 1e39",       "{\"channels\":[" CH_BASE ",\"scale\":1e39}]}",   true, 0, 1 },
        { "scale string",     "{\"channels\":[" CH_BASE ",\"scale\":\"abc\"}]}", true, 0, 1 },
        { "scale num string", "{\"channels\":[" CH_BASE ",\"scale\":\"0.25\"}]}", true, 0, 1 },
        { "scale bool",       "{\"channels\":[" CH_BASE ",\"scale\":true}]}",   true, 0, 1 },
        { "offset object",    "{\"channels\":[" CH_BASE ",\"offset\":{}}]}",    true, 0, 1 },
        { "outMul array",     "{\"channels\":[" CH_BASE ",\"outMul\":[1]}]}",   true, 0, 1 },
        { "scale underflow",  "{\"channels\":[" CH_BASE ",\"scale\":1e-999}]}", true, 1, 0 },
        // ids
        { "id junk string",   "{\"channels\":[{\"sourceId\":\"0x202junk\",\"bitLength\":16}]}", true, 0, 1 },
        { "id too big",       "{\"channels\":[{\"sourceId\":\"0x100000000\",\"bitLength\":16}]}", true, 0, 1 },
        { "id negative",      "{\"channels\":[{\"sourceId\":-1,\"bitLength\":16}]}", true, 0, 1 },
        { "id 1e10",          "{\"channels\":[{\"sourceId\":1e10,\"bitLength\":16}]}", true, 0, 1 },
        { "id empty string",  "{\"channels\":[{\"sourceId\":\"\",\"bitLength\":16}]}", true, 0, 1 },
        { "id object",        "{\"channels\":[{\"sourceId\":{},\"bitLength\":16}]}", true, 0, 1 },
        // partial damage keeps the healthy channels, in order
        { "mixed good/bad",
          "{\"channels\":[" CH_BASE ",\"name\":\"a\"},"
          "{\"sourceId\":514,\"bitLength\":99},"
          "{\"sourceId\":134,\"bitLength\":16,\"name\":\"b\"}]}", true, 2, 1 },
        // ArduinoJson stops at the end of the document; trailing bytes (e.g. a
        // stale tail from an older, longer file) do not invalidate it.
        { "trailing garbage", "{\"canBitrate\":250}zzzz", true, 0, 0 },
    };

    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        ProfileMeta m;
        ChannelDef  got[ChannelEngine::MAX_CHANNELS];
        memset(got, 0xA5, sizeof(got));
        ProfileParseResult r = parseProfile(CASES[i].json, strlen(CASES[i].json), m, got,
                                            ChannelEngine::MAX_CHANNELS);
        if (r.ok != CASES[i].ok || r.nChannels != CASES[i].nChannels ||
            r.nSkipped != CASES[i].nSkipped) {
            failf("garbage '%s': ok=%d n=%u skip=%u, expected ok=%d n=%u skip=%u",
                  CASES[i].label, (int)r.ok, (unsigned)r.nChannels,
                  (unsigned)r.nSkipped, (int)CASES[i].ok,
                  (unsigned)CASES[i].nChannels, (unsigned)CASES[i].nSkipped);
            return;
        }
        assertAcceptedDefsSane(got, r.nChannels, CASES[i].label);
        // On a failed parse the meta must be the documented safe default, not
        // half-filled from whatever parsed before the error.
        if (!r.ok) {
            TEST_ASSERT_EQUAL_UINT16(500, m.canBitrateKbps);
            TEST_ASSERT_TRUE(m.listenOnly);
            TEST_ASSERT_EQUAL_STRING("", m.name);
        }
    }

    // Order preservation on the mixed case: the survivors keep their positions,
    // because that order is what maps to RaceChrono channels.
    const char* mixed =
        "{\"channels\":[" CH_BASE ",\"name\":\"a\"},"
        "{\"sourceId\":514,\"bitLength\":99},"
        "{\"sourceId\":134,\"bitLength\":16,\"name\":\"b\"}]}";
    ProfileMeta m;
    ChannelDef  got[4];
    ProfileParseResult r = parseProfile(mixed, strlen(mixed), m, got, 4);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_STRING("a", got[0].name);
    TEST_ASSERT_EQUAL_STRING("b", got[1].name);
}

// Nesting deep enough to blow a recursive parser's stack must fail cleanly.
// ArduinoJson's default limit (10) is the guard -- never raise it. Below the
// limit the nested arrays are simply channel entries that are not objects, so
// they are skipped; above it the whole document is refused. Either way nothing
// is accepted and the stack survives.
void test_deep_nesting_is_rejected(void) {
    static char json[4096];
    for (int depth = 4; depth <= 512; depth *= 2) {
        size_t k = 0;
        k += snprintf(json + k, sizeof(json) - k, "{\"channels\":");
        for (int i = 0; i < depth && k + 2 < sizeof(json); i++) json[k++] = '[';
        for (int i = 0; i < depth && k + 2 < sizeof(json); i++) json[k++] = ']';
        json[k++] = '}';
        json[k]   = '\0';

        ProfileMeta m;
        ChannelDef  got[4];
        ProfileParseResult r = parseProfile(json, k, m, got, 4);
        if (r.nChannels != 0) {
            failf("nesting depth %d accepted %u channels", depth,
                  (unsigned)r.nChannels);
            return;
        }
        // Past ArduinoJson's nesting limit the document must be refused outright.
        if (depth >= 16 && r.ok) {
            failf("nesting depth %d parsed as ok", depth);
            return;
        }
    }
}

// =============================================================================
// 7. Numeric strings, bools, and string fields
// =============================================================================
void test_numeric_string_ids(void) {
    struct Case { const char* json; bool ok; uint32_t id; };
    static const Case CASES[] = {
        { "{\"channels\":[{\"sourceId\":\"0x202\",\"bitLength\":16}]}",     true,  514 },
        { "{\"channels\":[{\"sourceId\":\"514\",\"bitLength\":16}]}",       true,  514 },
        { "{\"channels\":[{\"sourceId\":\" 0x202 \",\"bitLength\":16}]}",   true,  514 },
        { "{\"channels\":[{\"sourceId\":\"0X202\",\"bitLength\":16}]}",     true,  514 },
        { "{\"channels\":[{\"sourceId\":\"0xFFFFFFFF\",\"bitLength\":16}]}", true, 4294967295u },
        { "{\"channels\":[{\"sourceId\":514.9,\"bitLength\":16}]}",         true,  514 },
        { "{\"channels\":[{\"sourceId\":\"0x202 junk\",\"bitLength\":16}]}", false, 0 },
        { "{\"channels\":[{\"sourceId\":\"-1\",\"bitLength\":16}]}",        false, 0 },
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        ProfileMeta m;
        ChannelDef  got[2];
        ProfileParseResult r = parseProfile(CASES[i].json, strlen(CASES[i].json), m, got, 2);
        TEST_ASSERT_TRUE(r.ok);
        if (CASES[i].ok) {
            if (r.nChannels != 1 || got[0].sourceId != CASES[i].id) {
                failf("id case %zu: n=%u id=%lu want %lu", i, (unsigned)r.nChannels,
                      (unsigned long)got[0].sourceId, (unsigned long)CASES[i].id);
                return;
            }
        } else if (r.nChannels != 0 || r.nSkipped != 1) {
            failf("id case %zu should be skipped (n=%u skip=%u)", i,
                  (unsigned)r.nChannels, (unsigned)r.nSkipped);
            return;
        }
    }
}

void test_bool_tolerance(void) {
    struct Case { const char* json; bool enabled; bool bigEndian; bool isSigned; };
    static const Case CASES[] = {
        { "{\"channels\":[" CH_BASE "}]}",                        true,  true,  false },
        { "{\"channels\":[" CH_BASE ",\"enabled\":false}]}",       false, true,  false },
        { "{\"channels\":[" CH_BASE ",\"enabled\":0}]}",           false, true,  false },
        { "{\"channels\":[" CH_BASE ",\"enabled\":1}]}",           true,  true,  false },
        { "{\"channels\":[" CH_BASE ",\"enabled\":\"false\"}]}",   true,  true,  false },
        { "{\"channels\":[" CH_BASE ",\"signed\":true}]}",         true,  true,  true  },
        { "{\"channels\":[" CH_BASE ",\"signed\":1}]}",            true,  true,  true  },
        { "{\"channels\":[" CH_BASE ",\"bigEndian\":false}]}",     true,  false, false },
        { "{\"channels\":[" CH_BASE ",\"bigEndian\":0}]}",         true,  false, false },
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        ProfileMeta m;
        ChannelDef  got[2];
        ProfileParseResult r = parseProfile(CASES[i].json, strlen(CASES[i].json), m, got, 2);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        if (got[0].enabled != CASES[i].enabled || got[0].bigEndian != CASES[i].bigEndian ||
            got[0].isSigned != CASES[i].isSigned) {
            failf("bool case %zu: en=%d be=%d sg=%d", i, (int)got[0].enabled,
                  (int)got[0].bigEndian, (int)got[0].isSigned);
            return;
        }
    }
}

// Names and units are free-form text. An unescaped quote or newline would
// produce a file that no longer parses -- which silently reverts the owner's
// whole profile to the built-in seed on the next boot.
void test_string_truncation_and_escaping(void) {
    const char* json =
        "{\"channels\":[{\"sourceId\":514,\"bitLength\":16,"
        "\"name\":\"012345678901234567890123456789\","
        "\"unit\":\"abcdefghijkl\"}]}";
    ProfileMeta m;
    ChannelDef  got[2];
    ProfileParseResult r = parseProfile(json, strlen(json), m, got, 2);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_STRING("01234567890123456789012", got[0].name);   // 23 chars
    TEST_ASSERT_EQUAL_STRING("abcdefg", got[0].unit);                   // 7 chars

    static const char* NAMES[] = {
        "a\"b", "a\\b", "a\nb", "a\tb", "a\rb", "\x01\x02\x1F", "\x7F",
        "caf\xC3\xA9", "\xFF\xFE", "\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"",
        "}{,:[]", "  ", "/slash\\"
    };
    for (size_t i = 0; i < sizeof(NAMES) / sizeof(NAMES[0]); i++) {
        ChannelDef d = nd2SeedChannel(0);
        memset(d.name, 0, sizeof(d.name));
        memset(d.unit, 0, sizeof(d.unit));
        strncpy(d.name, NAMES[i], sizeof(d.name) - 1);
        strncpy(d.unit, NAMES[i], sizeof(d.unit) - 1);

        char buf[1024];
        size_t need = serializeProfile(nd2SeedMeta(), &d, 1, buf, sizeof(buf));
        TEST_ASSERT_TRUE(need > 0 && need + 1 < sizeof(buf));

        ProfileMeta m2;
        ChannelDef  back[2];
        ProfileParseResult r2 = parseProfile(buf, need, m2, back, 2);
        if (!r2.ok || r2.nChannels != 1 || strcmp(back[0].name, d.name) != 0 ||
            strcmp(back[0].unit, d.unit) != 0) {
            failf("string case %zu: ok=%d n=%u name '%s' -> '%s'", i, (int)r2.ok,
                  (unsigned)r2.nChannels, d.name, back[0].name);
            return;
        }
    }

    // Escaping must not corrupt a profile's OTHER channels either: a rogue name
    // in the middle of the table still leaves a well-formed 12-channel file.
    buildSeedJson();
    ChannelDef defs[ChannelEngine::MAX_CHANNELS];
    memcpy(defs, SEED, sizeof(defs));
    snprintf(defs[5].name, sizeof(defs[5].name), "b\"a\\d\nn\tame");
    static char buf2[8192];
    size_t need2 = serializeProfile(nd2SeedMeta(), defs, SEED_N, buf2, sizeof(buf2));
    ProfileMeta m3;
    ChannelDef  back2[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r3 = parseProfile(buf2, need2, m3, back2,
                                         ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r3.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r3.nChannels);
    TEST_ASSERT_EQUAL_STRING(defs[5].name, back2[5].name);
    assertDecodeIdentical(defs, back2, SEED_N, "rogue name decode");
}

// =============================================================================
// 8. Capacity, counters, and output-buffer bounds
// =============================================================================
void test_capacity_and_skip_counters(void) {
    // 40 channels into a 32-slot table: first 32 kept, remainder counted.
    static char json[16384];
    size_t k = 0;
    k += snprintf(json + k, sizeof(json) - k, "{\"channels\":[");
    for (int i = 0; i < 40; i++) {
        k += snprintf(json + k, sizeof(json) - k, "%s{\"sourceId\":%d,\"bitLength\":8}",
                      i ? "," : "", 256 + i);
    }
    k += snprintf(json + k, sizeof(json) - k, "]}");

    ProfileMeta m;
    static ChannelDef got[ChannelEngine::MAX_CHANNELS + 4];
    memset(got, 0xA5, sizeof(got));
    ChannelDef canary[4];
    memcpy(canary, &got[ChannelEngine::MAX_CHANNELS], sizeof(canary));

    ProfileParseResult r = parseProfile(json, k, m, got, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(8, (uint32_t)r.nSkipped);
    TEST_ASSERT_EQUAL_INT(0, memcmp(canary, &got[ChannelEngine::MAX_CHANNELS],
                                    sizeof(canary)));   // nothing written past maxOut
    assertAcceptedDefsSane(got, r.nChannels, "40 channels");
    for (uint32_t i = 0; i < r.nChannels; i++) {
        TEST_ASSERT_EQUAL_UINT32(256 + i, got[i].sourceId);   // order preserved
    }

    // maxOut smaller than the file: the first maxOut survive, rest counted.
    memset(got, 0xA5, sizeof(got));
    memcpy(canary, &got[3], sizeof(canary));
    r = parseProfile(json, k, m, got, 3);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(37, (uint32_t)r.nSkipped);
    TEST_ASSERT_EQUAL_INT(0, memcmp(canary, &got[3], sizeof(canary)));

    // maxOut 0 / out == nullptr: meta-only parse, nothing written anywhere.
    memset(got, 0xA5, sizeof(got));
    memcpy(canary, got, sizeof(canary));
    r = parseProfile(json, k, m, got, 0);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_INT(0, memcmp(canary, got, sizeof(canary)));

    r = parseProfile(json, k, m, 0, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);

    // A malformed file is still refused in meta-only mode.
    r = parseProfile("{\"channels\":42}", 15, m, 0, 0);
    TEST_ASSERT_FALSE(r.ok);

    // nSkipped is a uint8_t: 300 bad entries must saturate, never wrap to a
    // number that reads like success.
    k = 0;
    k += snprintf(json + k, sizeof(json) - k, "{\"channels\":[");
    for (int i = 0; i < 300; i++) {
        k += snprintf(json + k, sizeof(json) - k, "%s{\"bitLength\":8}", i ? "," : "");
    }
    k += snprintf(json + k, sizeof(json) - k, "]}");
    r = parseProfile(json, k, m, got, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(255, (uint32_t)r.nSkipped);
}

// =============================================================================
// 9. Fuzz: truncation and bit flips
// =============================================================================
// Every prefix of a good profile: parse must not crash, and must only report
// success once the document is actually complete (the trailing newline is the
// one byte that is optional).
void test_truncation_fuzz(void) {
    buildSeedJson();
    size_t okCount = 0;
    for (size_t len = 0; len <= GOOD_LEN; len++) {
        ProfileMeta m;
        ChannelDef  got[ChannelEngine::MAX_CHANNELS];
        ProfileParseResult r = parseProfile(GOOD, len, m, got,
                                            ChannelEngine::MAX_CHANNELS);
        if (!r.ok) continue;
        okCount++;
        if (len < GOOD_LEN - 1) {
            failf("prefix of %zu/%zu bytes parsed as a complete profile", len, GOOD_LEN);
            return;
        }
        // A truncated table must never load as a partial profile.
        TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r.nChannels);
        assertAcceptedDefsSane(got, r.nChannels, "truncation fuzz");
    }
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)okCount);   // full text, and without the \n
}

// Random byte flips in a good profile. Nothing may crash, and anything the
// codec chooses to accept must still be a def the engine can run.
void test_byte_flip_fuzz(void) {
    buildSeedJson();
    rngState = 0xC0FFEE42u;

    static char mut[sizeof(GOOD)];
    size_t okCount = 0, chanTotal = 0;

    for (int iter = 0; iter < 4000; iter++) {
        memcpy(mut, GOOD, GOOD_LEN + 1);
        int flips = 1 + (int)(xorshift32() % 4);
        for (int f = 0; f < flips; f++) {
            size_t pos = xorshift32() % GOOD_LEN;
            switch (xorshift32() % 3) {
                case 0:  mut[pos] = (char)(xorshift32() & 0xFF); break;   // random byte
                case 1:  mut[pos] ^= (char)(1u << (xorshift32() % 8)); break;
                default: mut[pos] = (char)"{}[],:\"\\0123456789eE.-+ \n\t"
                                          [xorshift32() % 25]; break;     // structural
            }
        }

        ProfileMeta m;
        ChannelDef  got[ChannelEngine::MAX_CHANNELS + 2];
        memset(got, 0xA5, sizeof(got));
        ChannelDef canary[2];
        memcpy(canary, &got[ChannelEngine::MAX_CHANNELS], sizeof(canary));

        ProfileParseResult r = parseProfile(mut, GOOD_LEN, m, got,
                                            ChannelEngine::MAX_CHANNELS);
        if (memcmp(canary, &got[ChannelEngine::MAX_CHANNELS], sizeof(canary)) != 0) {
            failf("iter %d: parse wrote past maxOut", iter);
            return;
        }
        if (!r.ok) {
            TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
            continue;
        }
        okCount++;
        chanTotal += r.nChannels;
        if (r.nChannels > ChannelEngine::MAX_CHANNELS) {
            failf("iter %d: nChannels %u exceeds the table", iter, (unsigned)r.nChannels);
            return;
        }
        assertAcceptedDefsSane(got, r.nChannels, "byte-flip fuzz");
        // Whatever survived must be runnable: decoding a fixture must not crash
        // and must respect the table bounds.
        ChannelEngine e;
        e.clear();
        for (uint8_t i = 0; i < r.nChannels; i++) e.addChannel(got[i]);
        for (size_t fi = 0; fi < NFIXTURES; fi++) {
            ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
            size_t n = e.process(FIXTURES[fi].id, FIXTURES[fi].data, FIXTURES[fi].dlc,
                                 out, ChannelEngine::MAX_CHANNELS);
            TEST_ASSERT_TRUE(n <= ChannelEngine::MAX_CHANNELS);
        }
        // The meta must always be sane, even from a mangled file.
        TEST_ASSERT_TRUE(m.canBitrateKbps >= 1);
        TEST_ASSERT_EQUAL_UINT8('\0', m.name[sizeof(m.name) - 1]);
    }
    printf("      [%zu/4000 mutations still parsed, %zu channels accepted]\n",
           okCount, chanTotal);
    TEST_ASSERT_TRUE(okCount > 0);        // the fuzz must actually reach the parser
}

// =============================================================================
// 10. Profile names become filenames
// =============================================================================
void test_sanitize_profile_name(void) {
    char dst[24];

    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "mazda_nd2"));
    TEST_ASSERT_EQUAL_STRING("mazda_nd2", dst);

    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "Car-2_v3"));
    TEST_ASSERT_EQUAL_STRING("Car-2_v3", dst);

    // path traversal cannot survive: '/' and '.' are simply not kept
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "../../etc/passwd"));
    TEST_ASSERT_EQUAL_STRING("etcpasswd", dst);
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "/profiles/x.json"));
    TEST_ASSERT_EQUAL_STRING("profilesxjson", dst);
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "a\\b"));
    TEST_ASSERT_EQUAL_STRING("ab", dst);
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "~tmp"));
    TEST_ASSERT_EQUAL_STRING("tmp", dst);

    // nothing usable -> false, and the caller substitutes the default
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, sizeof(dst), ""));
    TEST_ASSERT_EQUAL_STRING("", dst);
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, sizeof(dst), "..."));
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, sizeof(dst), "/../"));
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, sizeof(dst), "   "));
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, sizeof(dst), 0));
    TEST_ASSERT_EQUAL_STRING("", dst);

    // non-ASCII is dropped byte by byte ("café" -> "caf")
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "caf\xC3\xA9"));
    TEST_ASSERT_EQUAL_STRING("caf", dst);
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "a b"));
    TEST_ASSERT_EQUAL_STRING("ab", dst);

    // truncation to cap-1, always NUL-terminated
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst),
                                         "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"));
    TEST_ASSERT_EQUAL_UINT32(sizeof(dst) - 1, (uint32_t)strlen(dst));

    // tiny and degenerate buffers
    char small[2];
    TEST_ASSERT_TRUE(sanitizeProfileName(small, sizeof(small), "abc"));
    TEST_ASSERT_EQUAL_STRING("a", small);
    char one[1];
    one[0] = 'Z';
    TEST_ASSERT_FALSE(sanitizeProfileName(one, 1, "abc"));
    TEST_ASSERT_EQUAL_UINT8('\0', one[0]);
    TEST_ASSERT_FALSE(sanitizeProfileName(dst, 0, "abc"));
    TEST_ASSERT_FALSE(sanitizeProfileName(0, sizeof(dst), "abc"));

    // a sanitized name is idempotent (I3 will re-sanitize on every API call)
    char twice[24];
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "../../etc/passwd"));
    TEST_ASSERT_TRUE(sanitizeProfileName(twice, sizeof(twice), dst));
    TEST_ASSERT_EQUAL_STRING(dst, twice);
}

// =============================================================================
// 10b. Name length is enforced at the API door, not by the sanitizer
// =============================================================================
// sanitizeProfileName TRUNCATES. That is correct where it runs on the boot path
// (hostile NVS must still yield a usable name), but it means two different long
// names collapse onto one file -- an owner's silent overwrite. profileNameFits
// is what the HTTP handlers ask before they touch anything.
void test_profile_name_fits(void) {
    TEST_ASSERT_TRUE(profileNameFits("mazda_nd2"));
    TEST_ASSERT_TRUE(profileNameFits("a"));
    TEST_ASSERT_TRUE(profileNameFits("12345678901234567890123"));       // 23 kept
    TEST_ASSERT_FALSE(profileNameFits("123456789012345678901234"));     // 24 kept

    // Dropped characters do not count against the budget: 25 raw, 23 kept.
    TEST_ASSERT_TRUE(profileNameFits("12345678901234567890123!!"));

    // Nothing usable is not a name either.
    TEST_ASSERT_FALSE(profileNameFits(""));
    TEST_ASSERT_FALSE(profileNameFits("..."));
    TEST_ASSERT_FALSE(profileNameFits("   "));
    TEST_ASSERT_FALSE(profileNameFits(0));

    // The exact collision being prevented: a name that fits round-trips whole,
    // one that does not comes back as the SAME string as its 23-char prefix.
    char dst[24], pre[24];
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), "12345678901234567890123"));
    TEST_ASSERT_EQUAL_STRING("12345678901234567890123", dst);
    TEST_ASSERT_TRUE(sanitizeProfileName(pre, sizeof(pre), "123456789012345678901234"));
    TEST_ASSERT_EQUAL_STRING(dst, pre);
    TEST_ASSERT_FALSE(profileNameFits("123456789012345678901234"));
}

// =============================================================================
// 10c. Save consent -- the B1 predicate
// =============================================================================
// I3 stage-4 finding B1: a corrupt profile was silently DESTROYED by the first
// channel edit. loadFromFile's two failure returns leave skippedOnLoad at 0, so
// a guard that looked only at that counter let the save through and the atomic
// writer replaced the owner's only tuning copy with the built-in seed -- against
// the module's own "never auto-repair, never auto-delete" contract. This is the
// predicate that guard asks now. Weakening it re-opens B1.
void test_profile_save_needs_consent_truth_table(void) {
    // The four states that actually occur on the device.
    TEST_ASSERT_FALSE(profileSaveNeedsConsent(true,  0, true,  false));  // clean load
    TEST_ASSERT_FALSE(profileSaveNeedsConsent(false, 0, false, false));  // first boot
    TEST_ASSERT_TRUE (profileSaveNeedsConsent(true,  1, true,  false));  // partial skip
    TEST_ASSERT_TRUE (profileSaveNeedsConsent(false, 0, true,  false));  // B1: unparsed

    // Full 8-row table without force: blocked iff skipped, or a file exists
    // that did not load.
    for (int fl = 0; fl < 2; fl++) {
        for (int sk = 0; sk < 2; sk++) {
            for (int ex = 0; ex < 2; ex++) {
                int want = (sk > 0 || (fl == 0 && ex != 0)) ? 1 : 0;
                int got  = profileSaveNeedsConsent(fl != 0, (uint8_t)sk,
                                                   ex != 0, false) ? 1 : 0;
                TEST_ASSERT_EQUAL_INT(want, got);
            }
        }
    }

    // force is the owner's explicit yes: it clears every blocked state, and
    // only the owner can supply it.
    for (int fl = 0; fl < 2; fl++) {
        for (int sk = 0; sk < 2; sk++) {
            for (int ex = 0; ex < 2; ex++) {
                TEST_ASSERT_FALSE(profileSaveNeedsConsent(fl != 0, (uint8_t)sk,
                                                          ex != 0, true));
            }
        }
    }

    // Any non-zero skip count blocks, not just 1.
    TEST_ASSERT_TRUE(profileSaveNeedsConsent(true, 255, true, false));
    TEST_ASSERT_TRUE(profileSaveNeedsConsent(false, 255, false, false));
}

// =============================================================================
// 10d. The two name functions share ONE character set — whole domain
// =============================================================================
// profileNameFits counts what sanitizeProfileName would keep. They are separate
// functions with one shared predicate behind them, and the whole point of the
// API door check is that its answer matches what the sanitizer will actually do
// to the name. Drift in either direction is a defect: a permissive fits() lets a
// name through that then truncates onto another profile's file (the N8
// collision), a strict one refuses names that would have been fine. Every byte,
// not a sample.
void test_name_charset_shared_whole_domain(void) {
    for (int c = 1; c < 256; c++) {
        char one[2]  = { (char)c, '\0' };
        char dst[24] = { 0 };

        bool kept  = sanitizeProfileName(dst, sizeof(dst), one) && dst[0] == (char)c;
        bool fits  = profileNameFits(one);
        if (kept != fits) {
            failf("byte %d ('%c'): sanitizer keeps=%d but fits=%d",
                  c, (c >= 32 && c < 127) ? c : '?', (int)kept, (int)fits);
            return;
        }

        // And when it is kept, it must be kept AS ITSELF -- no case folding, no
        // substitution -- because the kept string becomes a filename.
        if (kept && strlen(dst) != 1) {
            failf("byte %d expanded to %zu chars", c, strlen(dst));
            return;
        }
    }

    // Non-vacuity: the loop above passes trivially if both functions reject
    // everything. Pin the actual set: 62 alphanumerics + '_' + '-' = 64.
    int keptCount = 0;
    for (int c = 1; c < 256; c++) {
        char one[2] = { (char)c, '\0' };
        if (profileNameFits(one)) keptCount++;
    }
    TEST_ASSERT_EQUAL_INT(64, keptCount);
}

// =============================================================================
// 10e. Name length: the whole boundary, and the collision it prevents
// =============================================================================
// PROFILE_NAME_MAX is the contract between the door check and the 24-byte name
// buffers everything downstream uses. Walk every length across the boundary and
// assert the pair of properties the door exists for: fits() is true exactly for
// 1..PROFILE_NAME_MAX kept characters, and EVERY over-long name sanitizes to the
// same string as its PROFILE_NAME_MAX-char prefix -- which is the silent
// overwrite (two owner profiles, one file) that the 400 prevents.
void test_profile_name_fits_length_domain(void) {
    TEST_ASSERT_EQUAL_INT(23, PROFILE_NAME_MAX);   // buffers are char[24]

    for (size_t k = 0; k <= 30; k++) {
        char raw[64];
        for (size_t i = 0; i < k; i++) raw[i] = (char)('a' + (i % 26));
        raw[k] = '\0';

        bool want = (k >= 1 && k <= (size_t)PROFILE_NAME_MAX);
        if (profileNameFits(raw) != want) {
            failf("%zu kept chars: fits=%d, want %d", k,
                  (int)profileNameFits(raw), (int)want);
            return;
        }

        char dst[24];
        bool ok = sanitizeProfileName(dst, sizeof(dst), raw);
        TEST_ASSERT_EQUAL_INT((int)(k > 0), (int)ok);
        size_t expect = k > (size_t)PROFILE_NAME_MAX ? (size_t)PROFILE_NAME_MAX : k;
        if (strlen(dst) != expect) {
            failf("%zu kept chars sanitized to %zu, want %zu", k, strlen(dst), expect);
            return;
        }

        // The collision, stated as a property rather than one example.
        if (k > (size_t)PROFILE_NAME_MAX) {
            char prefix[64], pdst[24];
            memcpy(prefix, raw, PROFILE_NAME_MAX);
            prefix[PROFILE_NAME_MAX] = '\0';
            TEST_ASSERT_TRUE(sanitizeProfileName(pdst, sizeof(pdst), prefix));
            if (strcmp(dst, pdst) != 0) {
                failf("%zu-char name did not collide with its prefix", k);
                return;
            }
            TEST_ASSERT_TRUE(profileNameFits(prefix));    // the prefix is legal
        }
    }

    // Dropped characters are not part of the budget: they never reach the file.
    char padded[64];
    for (size_t i = 0; i < (size_t)PROFILE_NAME_MAX; i++) padded[i] = 'z';
    strcpy(padded + PROFILE_NAME_MAX, "/../.././");
    TEST_ASSERT_TRUE(profileNameFits(padded));
    char dst[24];
    TEST_ASSERT_TRUE(sanitizeProfileName(dst, sizeof(dst), padded));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)PROFILE_NAME_MAX, (uint32_t)strlen(dst));
}

// =============================================================================
// 10f. A name that fits leaves room for the write scratch files
// =============================================================================
// profiles.cpp builds "<PROFILE_DIR>/<name>.json" and then derives "<path>.~tmp"
// and "<path>.~old" from it, all in char[64]. If a name were ever allowed to
// grow, snprintf would TRUNCATE silently and the two scratch names could collide
// with each other (or with the target), which would turn the atomic write into a
// self-destructing one. PROFILE_NAME_MAX is what keeps that impossible, so pin
// the arithmetic here — the one place a native test can see it.
void test_scratch_path_budget(void) {
    const char* dir = "/profiles";          // mirrors PROFILE_DIR in profiles.h
    const size_t BUF = 64;                  // mirrors the char[64] path buffers

    char name[64];
    for (size_t i = 0; i < (size_t)PROFILE_NAME_MAX; i++) name[i] = 'w';
    name[PROFILE_NAME_MAX] = '\0';

    char path[64], tmp[64], old[64];
    int pn = snprintf(path, BUF, "%s/%s.json", dir, name);
    int tn = snprintf(tmp,  BUF, "%s.~tmp", path);
    int on = snprintf(old,  BUF, "%s.~old", path);

    // snprintf returns what it WANTED to write: equal to strlen means no cut.
    TEST_ASSERT_EQUAL_INT((int)strlen(path), pn);
    TEST_ASSERT_EQUAL_INT((int)strlen(tmp),  tn);
    TEST_ASSERT_EQUAL_INT((int)strlen(old),  on);
    TEST_ASSERT_TRUE((size_t)tn < BUF);
    TEST_ASSERT_TRUE((size_t)on < BUF);

    // Three distinct paths, always.
    TEST_ASSERT_TRUE(strcmp(tmp, old)  != 0);
    TEST_ASSERT_TRUE(strcmp(tmp, path) != 0);
    TEST_ASSERT_TRUE(strcmp(old, path) != 0);

    // And the scratch suffix must not survive the profile listing filter, which
    // keeps only names ending in ".json".
    TEST_ASSERT_NULL(strstr(tmp + strlen(tmp) - 5, ".json"));
}

// =============================================================================
// 10g. Consent is driven by what the PARSER actually returns
// =============================================================================
// B1 was not a bug in the consent rule, it was a bug in which signal the guard
// read: skippedOnLoad alone, which the parser leaves at 0 for BOTH of its
// failure returns. So test the join, not the predicate in isolation -- mirror
// exactly what Profiles::loadFromFile does with a ProfileParseResult, feed the
// state it produces into the predicate, and assert against the real document
// shapes an owner can put on the card.
static void loadOutcome(const char* doc, bool& fileLoaded, uint8_t& skipped) {
    // Boot/pre-load state, per Profiles::begin().
    fileLoaded = false;
    skipped    = 0;

    ProfileMeta m;
    ChannelDef  got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(doc, strlen(doc), m, got,
                                        ChannelEngine::MAX_CHANNELS);

    if (!r.ok) return;                                    // profiles.cpp:320
    if (r.nChannels == 0 && r.nSkipped > 0) return;        // profiles.cpp:333
    fileLoaded = true;                                     // profiles.cpp:349
    skipped    = r.nSkipped;
}

void test_consent_matches_real_parse_outcomes(void) {
    struct Case { const char* doc; bool wantConsent; const char* why; };
    static const Case CASES[] = {
        { "{\"name\":\"x\",\"channels\":[{\"sourceId\":514,\"bitLength\":16}]}",
          false, "clean file: live table IS the file" },
        { "{\"name\":\"x\",\"channels\":[{\"sourceId\":514,\"bitLength\":16},"
          "{\"sourceId\":514,\"bitLength\":99}]}",
          true,  "partial: saving would drop the owner's skipped channel" },
        { "{\"name\":\"x\",\"channels\":[{\"sourceId\":514,\"bitLength\":99}]}",
          true,  "B1 trigger 2: all rejected, parser reports skipped=0 upstream" },
        { "{\"name\":\"x\",\"channels\":\"[]\"}",
          true,  "B1 trigger 1: malformed document, seed is running" },
        { "not json at all",
          true,  "B1 trigger 1: unparseable bytes are still owner data" },
        { "",
          true,  "empty/short read: the file is there and did not load" },
        { "{\"name\":\"x\",\"channels\":[]}",
          false, "legally empty: nothing in the file to lose" },
    };

    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        bool    fl = false;
        uint8_t sk = 0;
        loadOutcome(CASES[i].doc, fl, sk);

        // The file is ON DISK in every one of these cases -- that is what makes
        // it owner data worth a 409.
        bool got = profileSaveNeedsConsent(fl, sk, true, false);
        if (got != CASES[i].wantConsent) {
            failf("case %zu (%s): loaded=%d skipped=%u -> consent=%d, want %d",
                  i, CASES[i].why, (int)fl, (unsigned)sk,
                  (int)got, (int)CASES[i].wantConsent);
            return;
        }

        // force=1 is the owner saying yes, and it always wins.
        TEST_ASSERT_FALSE(profileSaveNeedsConsent(fl, sk, true, true));

        // With NO file on disk there is nothing to destroy: a first boot must
        // never 409, whatever the parse of some other document said.
        TEST_ASSERT_EQUAL_INT((int)(sk > 0),
                              (int)profileSaveNeedsConsent(fl, sk, false, false));
    }
}

// =============================================================================
// 10h. The guard's DISK-STATE join (F-E)
// =============================================================================
// profileSaveNeedsConsent takes a bool for "owner data is on disk", and the file
// existing is not the only way that is true: when fsWriteAtomic's rename does not
// take, /profiles/<active>.json is ABSENT and "<path>.~old" is the owner's only
// complete copy -- which the very next save deletes (fsWriteAtomic clears the
// scratch before it renames). profileExists() cannot see that, so F-E was a save
// through a state that looked exactly like a first boot.
//
// Same technique as 10g: native cannot run the handler or FFat, so mirror the
// join in web_server.cpp channelsWriteBlocked() and pin its truth table. This
// fails if the scratch term is ever dropped from that expression.
static bool writeBlockedFor(bool fileLoaded, uint8_t skipped,
                            bool targetExists, bool scratchHeld, bool force) {
    bool exists = targetExists;
    bool held   = !exists && scratchHeld;               // web_server.cpp
    return profileSaveNeedsConsent(fileLoaded, skipped, exists || held, force);
}

void test_consent_join_sees_held_scratch(void) {
    // The F-E state itself: seed running, nothing skipped, no file -- but the
    // scratch holds the profile. Consent required, and force is the way through.
    TEST_ASSERT_TRUE (writeBlockedFor(false, 0, false, true,  false));
    TEST_ASSERT_FALSE(writeBlockedFor(false, 0, false, true,  true));

    // A genuine first boot -- no file, no scratch -- must still never block, or
    // the device could not seed itself.
    TEST_ASSERT_FALSE(writeBlockedFor(false, 0, false, false, false));

    // Whole 2x2 of on-disk shapes, with the engine on the seed. Only "nothing on
    // disk at all" is free to write.
    for (int t = 0; t < 2; t++) {
        for (int s = 0; s < 2; s++) {
            bool want = (t != 0) || (s != 0);
            if (writeBlockedFor(false, 0, t != 0, s != 0, false) != want) {
                failf("target=%d scratch=%d: blocked=%d, want %d", t, s,
                      (int)writeBlockedFor(false, 0, t != 0, s != 0, false),
                      (int)want);
                return;
            }
        }
    }

    // A held scratch cannot mask the counter, and it cannot invent a block on a
    // clean load either: with the file present and parsed, the scratch term is
    // not even consulted (a stale ".~old" next to a good file is just litter).
    TEST_ASSERT_TRUE (writeBlockedFor(true,  1, true,  true,  false));
    TEST_ASSERT_TRUE (writeBlockedFor(true,  1, true,  false, false));
    TEST_ASSERT_FALSE(writeBlockedFor(true,  0, true,  true,  false));
    TEST_ASSERT_FALSE(writeBlockedFor(true,  0, true,  false, false));
}

// =============================================================================
// 10i. The held-scratch predicate, and why its legacy term is a FLAG
// =============================================================================
// Mirror of Profiles::scratchHeldAtPath (profiles.cpp:439). TWO scratch names can
// hold a profile's only complete copy: this firmware's per-target "<path>.~old",
// and the single global /profiles/~old.json that the firmware on the car right now
// writes. The global one belongs to whichever profile begin() would rename it onto
// -- only ever the ACTIVE one -- so it is a per-call flag, not a constant, and
// both settings of it are load-bearing: counted for every path it would refuse
// every new profile name until a reboot cleaned it up; counted for none, a write
// to the ACTIVE name deletes those bytes with no consent asked.
static bool scratchHeldFor(bool targetExists, bool perTargetScratch,
                           bool legacyScratch, bool legacyCounts) {
    if (targetExists) return false;
    if (perTargetScratch) return true;
    return legacyCounts && legacyScratch;
}

void test_scratch_held_legacy_is_scoped(void) {
    // The file being there settles it -- a scratch beside a good file is litter,
    // and begin() drops it -- whatever else is on disk.
    for (int s = 0; s < 2; s++) {
        for (int l = 0; l < 2; l++) {
            for (int f = 0; f < 2; f++) {
                TEST_ASSERT_FALSE(scratchHeldFor(true, s != 0, l != 0, f != 0));
            }
        }
    }

    // A per-target scratch is held whatever the flag says: those bytes were
    // written under this exact path and can belong to no other profile.
    TEST_ASSERT_TRUE(scratchHeldFor(false, true, false, false));
    TEST_ASSERT_TRUE(scratchHeldFor(false, true, false, true));

    // The global scratch is held only where it may legitimately be claimed.
    TEST_ASSERT_TRUE (scratchHeldFor(false, false, true, true));
    TEST_ASSERT_FALSE(scratchHeldFor(false, false, true, false));

    // Nothing on disk at all is a genuine first boot and must stay writable, or
    // the device could not seed itself.
    TEST_ASSERT_FALSE(scratchHeldFor(false, false, false, true));
    TEST_ASSERT_FALSE(scratchHeldFor(false, false, false, false));

    // The predicate is what the write guard consumes: on the active profile --
    // where the flag is set -- every held shape blocks an unforced save, and
    // force stays the one way through.
    for (int t = 0; t < 2; t++) {
        for (int s = 0; s < 2; s++) {
            for (int l = 0; l < 2; l++) {
                bool held = scratchHeldFor(t != 0, s != 0, l != 0, true);
                bool want = (t != 0) || held;
                if (writeBlockedFor(false, 0, t != 0, held, false) != want) {
                    failf("target=%d self=%d legacy=%d: held=%d, guard blocked=%d, want %d",
                          t, s, l, (int)held,
                          (int)writeBlockedFor(false, 0, t != 0, held, false), (int)want);
                    return;
                }
                TEST_ASSERT_FALSE(writeBlockedFor(false, 0, t != 0, held, true));
            }
        }
    }
}

// =============================================================================
// 10j. begin()'s two-phase rescue: a boot may never drop the last copy
// =============================================================================
// Model of Profiles::begin()'s recovery (profiles.cpp:255-280) -- the only code
// that renames a scratch back over a profile. Three slots can hold bytes: the
// target, this firmware's per-target scratch, and the pre-I3 global one. The
// per-target bytes are always the NEWER tuning, because only this firmware writes
// that name. FatFs renames can fail, so every disk shape is run with each phase's
// rename both taking and not taking. Native cannot mount FFat; the state machine
// is what is checkable here, and the invariants asserted below do not depend on
// the transcription being right -- they are properties any correct rescue has.
enum { BYTES_NONE = 0, BYTES_OLD = 1, BYTES_NEW = 2 };

struct BootDisk { int target, self, legacy; bool held; };

static BootDisk modelBoot(int target, int self, int legacy,
                          bool rename1Ok, bool rename2Ok) {
    BootDisk d;
    d.target = target; d.self = self; d.legacy = legacy; d.held = false;

    // Phase 1: rescueTarget() on the per-target scratch, first so its newer
    // bytes always win over whatever an older firmware left lying around.
    if (!d.target && d.self && rename1Ok) { d.target = d.self; d.self = BYTES_NONE; }
    if (!d.target && d.self) d.held = true;
    if (d.target) d.self = BYTES_NONE;

    // Phase 2: the legacy global name, skipped while phase 1 is holding a copy.
    if (!d.held && !d.target && d.legacy) {
        if (rename2Ok) { d.target = d.legacy; d.legacy = BYTES_NONE; }
        if (!d.target && d.legacy) d.held = true;
    }
    if (d.target) d.legacy = BYTES_NONE;
    return d;
}

void test_boot_rescue_keeps_the_last_copy(void) {
    for (int t = 0; t < 2; t++) {
    for (int s = 0; s < 2; s++) {
    for (int l = 0; l < 2; l++) {
    for (int r1 = 0; r1 < 2; r1++) {
    for (int r2 = 0; r2 < 2; r2++) {
        bool had = (t || s || l);
        BootDisk d = modelBoot(t ? BYTES_OLD : BYTES_NONE,
                               s ? BYTES_NEW : BYTES_NONE,
                               l ? BYTES_OLD : BYTES_NONE, r1 != 0, r2 != 0);

        // 1. The boot never destroys the last complete copy.
        if (had && !d.target && !d.self && !d.legacy) {
            failf("t=%d s=%d l=%d r1=%d r2=%d: boot dropped every copy",
                  t, s, l, r1, r2);
            return;
        }
        // 2. It never installs the OLDER legacy bytes while the newer per-target
        //    ones are still parked in a scratch. That file parses, so no arm of
        //    the consent guard fires and the next save deletes the newer copy --
        //    while the car runs the older tuning.
        if (d.target == BYTES_OLD && d.self == BYTES_NEW) {
            failf("t=%d s=%d l=%d r1=%d r2=%d: older bytes at the target, newer "
                  "ones stranded in a scratch", t, s, l, r1, r2);
            return;
        }
        // 3. Whatever survives stays VISIBLE to the writers: a missing file with
        //    any scratch left must read as held, legacy counted (this is the
        //    active profile, whose right that is -- 10i). An unheld gap here is
        //    precisely a silent-loss window.
        bool survivor = !d.target && (d.self || d.legacy);
        if (survivor && !scratchHeldFor(d.target != BYTES_NONE, d.self != BYTES_NONE,
                                        d.legacy != BYTES_NONE, true)) {
            failf("t=%d s=%d l=%d r1=%d r2=%d: the surviving copy is invisible to "
                  "the write guard", t, s, l, r1, r2);
            return;
        }
        // 4. And begin()'s own flag agrees with that predicate, so the serial
        //    line, the page banner and the 409 can never disagree about it.
        if (d.held != survivor) {
            failf("t=%d s=%d l=%d r1=%d r2=%d: rescueHeld=%d but survivor=%d",
                  t, s, l, r1, r2, (int)d.held, (int)survivor);
            return;
        }
    }}}}}
}

// =============================================================================
// 10k. Every caller of the held predicate answers its flag honestly (F-F)
// =============================================================================
// scratchHeldAtPath() takes the legacy term as a caller-supplied FLAG, so the
// predicate can be perfectly right (10i) and the device still lose the owner's
// tuning: F-F was three of six callers passing a hardcoded false, and the one
// name that buys is the ACTIVE profile's -- the name the firmware on the car
// right now parks under /profiles/~old.json when a write is interrupted.
//
// What is pinned here is deliberately NOT "the flag equals strcmp(dst,_active)"
// -- that is the source restated, and it would agree with the bug as readily as
// with the fix. It is the reason the flag exists: a writer must refuse exactly
// when landing bytes at its destination would destroy the last complete copy of
// a profile. Everything a write destroys:
//
//   <dst>.~old           fsWriteAtomic removes it before it renames (:115)
//   /profiles/~old.json  the write does not touch it -- but once the target
//                        exists, the NEXT boot's cleanup drops it (:274), and
//                        that scratch only ever holds the ACTIVE profile
//
// so the legacy term is load-bearing on exactly the active name, and a caller
// that hardcodes it either way is asserting a fact about the disk it never
// looked at. Both directions are failures: hardcoded false silently overwrites
// the owner's only copy, hardcoded true lets one piece of pre-I2 litter refuse
// every new profile name until a reboot cleans it up.
static bool writeDestroysLastCopy(bool targetExists, bool perTargetScratch,
                                  bool legacyScratch, bool dstIsActive) {
    if (targetExists) return false;        // a scratch beside a good file is litter
    if (perTargetScratch) return true;     // written under this exact path
    return dstIsActive && legacyScratch;
}

enum LegacyArg { LEG_TRUE, LEG_FALSE, LEG_DST_IS_ACTIVE };

// The six call sites of scratchHeldAtPath(), and the term each one passes.
struct HeldCaller {
    const char* who;
    bool        pathIsAlwaysActive;   // the site's path is _active by construction
    LegacyArg   arg;
};

static const HeldCaller HELD_CALLERS[] = {
    { "scratchHeld",        true,  LEG_TRUE          },   // profiles.cpp:460
    { "profileScratchHeld", false, LEG_DST_IS_ACTIVE },   // :469
    { "activate",           false, LEG_DST_IS_ACTIVE },   // :585
    { "createProfile",      false, LEG_DST_IS_ACTIVE },   // :652   (was false: F-F)
    { "duplicateProfile",   false, LEG_DST_IS_ACTIVE },   // :682   (was false: F-F)
    { "renameProfile",      false, LEG_DST_IS_ACTIVE },   // :711   (was false: F-F)
};

static bool legacyArgValue(LegacyArg a, bool dstIsActive) {
    if (a == LEG_TRUE)  return true;
    if (a == LEG_FALSE) return false;
    return dstIsActive;
}

void test_held_scratch_callers_answer_honestly(void) {
    const size_t nCallers = sizeof(HELD_CALLERS) / sizeof(HELD_CALLERS[0]);

    // Six is the whole set -- if a seventh writer appears without a term, this
    // table is the place it has to be declared.
    TEST_ASSERT_EQUAL_size_t(6, nCallers);

    for (size_t c = 0; c < nCallers; c++) {
        const HeldCaller& hc = HELD_CALLERS[c];
        for (int a = 0; a < 2; a++) {
            bool dstIsActive = (a != 0);
            // A site whose path IS the active profile has one reachable point in
            // this domain; do not credit it for the other.
            if (hc.pathIsAlwaysActive && !dstIsActive) continue;

            bool flag = legacyArgValue(hc.arg, dstIsActive);

            for (int t = 0; t < 2; t++) {
            for (int s = 0; s < 2; s++) {
            for (int l = 0; l < 2; l++) {
                bool held   = scratchHeldFor(t != 0, s != 0, l != 0, flag);
                bool doomed = writeDestroysLastCopy(t != 0, s != 0, l != 0, dstIsActive);
                bool refuses = (t != 0) || held;    // the guard every writer runs

                // 1. No silent loss. This is F-F itself: with the term hardcoded
                //    off, t=0 s=0 l=1 on the active name reads unheld and the
                //    write lands on top of the owner's only copy.
                if (doomed && !refuses) {
                    failf("%s: dstActive=%d t=%d s=%d l=%d: writes over the last copy",
                          hc.who, (int)dstIsActive, t, s, l);
                    return;
                }
                // 2. No wedge. With nothing to lose the name stays writable, or
                //    the device could not seed itself and stray litter would
                //    reserve names it has no claim on.
                if (!doomed && t == 0 && refuses) {
                    failf("%s: dstActive=%d t=%d s=%d l=%d: refused with nothing to lose",
                          hc.who, (int)dstIsActive, t, s, l);
                    return;
                }
            }}}
        }
    }
}

// =============================================================================
// 10l. The recovery advice has to name a door that actually works (F-G)
// =============================================================================
// The two scratch names are rescued by DIFFERENT code, so "how do I get my
// profile back" has different answers depending on which one holds it:
//
//   <path>.~old          rescueTarget() (profiles.cpp:175) -- begin() phase 1
//                        runs it for the active name, activate() runs it for
//                        ANY name, so a reboot AND an activate both retry it
//   /profiles/~old.json  begin() phase 2 only (:262), and only onto
//                        pathFor(..., _active) -- a reboot retries it,
//                        activate() never touches it
//
// F-G was every by-name refusal saying "reboot", which does nothing for a
// non-active profile. The rule that replaced it switches on whether the name is
// the active one; this pins that the door it names is one that runs the rename.
enum Door { DOOR_REBOOT, DOOR_ACTIVATE };

static bool doorRetriesRescue(Door d, bool nameIsActive, bool legacyHolder) {
    if (legacyHolder) return d == DOOR_REBOOT && nameIsActive;   // phase 2, active only
    if (d == DOOR_ACTIVATE) return true;                         // rescueTarget, any name
    return nameIsActive;                                         // phase 1, active only
}

// web_server.cpp heldProfileErr(): the active name is told to reboot, every
// other name is told to activate.
static Door heldAdviceFor(bool nameIsActive) {
    return nameIsActive ? DOOR_REBOOT : DOOR_ACTIVATE;
}

void test_held_recovery_advice_names_a_working_door(void) {
    struct Shape { bool active; bool legacy; const char* what; };
    static const Shape SHAPES[] = {
        { true,  true,  "active profile held by the pre-I3 global scratch" },
        { true,  false, "active profile held by its own scratch"           },
        { false, false, "another profile held by its own scratch"          },
    };
    for (size_t i = 0; i < sizeof(SHAPES) / sizeof(SHAPES[0]); i++) {
        if (!doorRetriesRescue(heldAdviceFor(SHAPES[i].active),
                               SHAPES[i].active, SHAPES[i].legacy)) {
            failf("%s: the advice names a door that never runs the rename",
                  SHAPES[i].what);
            return;
        }
    }

    // The fourth shape -- a NON-active name held by the global scratch -- has no
    // door at all, either way. 10i/10k are what keep it unreachable (the legacy
    // term is only ever claimed for the active name); if that ever slipped, this
    // message would be a lie whichever branch it took.
    TEST_ASSERT_FALSE(doorRetriesRescue(DOOR_REBOOT,   false, true));
    TEST_ASSERT_FALSE(doorRetriesRescue(DOOR_ACTIVATE, false, true));

    // And the term the rule switches on must be computed from the SANITIZED
    // name. profileNameFits() bounds the KEPT characters -- it does not reject a
    // name carrying dropped ones -- so a name can pass the API door, address the
    // active profile, and still not compare equal to it. Every string below is
    // one an owner can paste into the create field.
    const char* active = "mazda_nd2";
    static const char* const FUZZY[] = {
        "mazda_nd2 ", " mazda_nd2", "mazda_nd2.", "\"mazda_nd2\"", "mazda_nd2\t",
    };
    for (size_t i = 0; i < sizeof(FUZZY) / sizeof(FUZZY[0]); i++) {
        char clean[PROFILE_NAME_MAX + 1];
        if (!profileNameFits(FUZZY[i])) {
            failf("[%s] does not reach the writers at all", FUZZY[i]);
            return;
        }
        TEST_ASSERT_TRUE(sanitizeProfileName(clean, sizeof(clean), FUZZY[i]));
        TEST_ASSERT_EQUAL_STRING(active, clean);        // it IS the active profile
        if (strcmp(FUZZY[i], active) == 0) {
            failf("[%s] should differ from the sanitized name", FUZZY[i]);
            return;
        }
        // Held by the global scratch: reboot is the only door, and only the
        // sanitized comparison finds it.
        TEST_ASSERT_TRUE(doorRetriesRescue(heldAdviceFor(strcmp(clean, active) == 0),
                                           true, true));
        TEST_ASSERT_FALSE(doorRetriesRescue(heldAdviceFor(strcmp(FUZZY[i], active) == 0),
                                            true, true));
    }
}

// =============================================================================
// 10m. A raw query arg must not decide a name-derived OUTPUT (F-I)
// =============================================================================
// /api/profiles/export takes a name, RESOLVES it through the sanitizer
// (Profiles::readProfile, profiles.cpp:501) and then makes two more decisions
// with the SAME string:
//
//   1. the live-serialize fallback -- `name == activeName()` -- which decides
//      whether an active profile with no file yet (no filesystem, or a failed
//      seed write) is exported or 404s
//   2. the Content-Disposition filename handed to the browser
//
// Both have to be made on the SANITIZED name, for exactly F-H's reason: the
// sanitizer DROPS characters, so a raw spelling can resolve to a profile and
// still not compare equal to its name. Decision 2 is the sharper one, because
// the value lands in a response HEADER and the one thing a header value may not
// carry is CR or LF -- and every byte the sanitizer drops is a byte an owner can
// put in a query string. The sibling log download builds the same header from a
// three-name whitelist (web_server.cpp:181 logFilenameForFile), never from the
// arg; this states that rule for profile names.
static void exportFilename(char* dst, size_t cap, const char* rawName) {
    char clean[PROFILE_NAME_MAX + 1];
    if (!sanitizeProfileName(clean, sizeof(clean), rawName)) clean[0] = '\0';
    snprintf(dst, cap, "%s.json", clean);
}

// Everything that can break out of `attachment; filename=<v>` or out of the
// header LINE. CR and LF are the response-splitting pair; space, ';' and '"'
// end the filename token.
static bool headerValueSafe(const char* v) {
    for (size_t i = 0; v[i] != '\0'; i++) {
        if (v[i] == '\r' || v[i] == '\n' || v[i] == ';' ||
            v[i] == '"'  || v[i] == ' ')  return false;
    }
    return true;
}

void test_export_name_decisions_use_the_sanitized_name(void) {
    const char* active = "mazda_nd2";

    // Every string below resolves to the active profile -- readProfile() reads
    // /profiles/mazda_nd2.json for all of them, so `have` is true and the header
    // is reached -- while carrying bytes the raw value must never emit. They are
    // only the DROPPED characters: anything kept would change the file read.
    static const char* const RAW[] = {
        "mazda_nd2\r\n",            // ?name=mazda_nd2%0d%0a -- splits the header
        "mazda_nd2\r\n\r\n",        // ends the headers early; the rest is body
        "mazda_nd2\n",              // LF alone
        "mazda_nd2\r",              // CR alone
        "mazda_nd2 ",               // ends the filename token (and F-H's case)
        "mazda_nd2;",
        "\"mazda_nd2\"",
        " mazda_nd2\r\n",
    };

    for (size_t i = 0; i < sizeof(RAW) / sizeof(RAW[0]); i++) {
        char clean[PROFILE_NAME_MAX + 1];
        TEST_ASSERT_TRUE(sanitizeProfileName(clean, sizeof(clean), RAW[i]));
        // It IS the active profile's file that gets read and returned.
        TEST_ASSERT_EQUAL_STRING(active, clean);

        // Decision 2: the filename names the profile actually served, and is a
        // value a header can hold.
        char fn[PROFILE_NAME_MAX + 8];
        exportFilename(fn, sizeof(fn), RAW[i]);
        TEST_ASSERT_EQUAL_STRING("mazda_nd2.json", fn);
        if (!headerValueSafe(fn)) {
            failf("[%s]: the sanitized filename is not header-safe", RAW[i]);
            return;
        }

        // ...and the raw name is not one. This is the defect stated as a test:
        // "attachment; filename=" + raw + ".json" put straight into
        // sendHeader() emits a header value that cannot be a header value.
        char rawFn[64];
        snprintf(rawFn, sizeof(rawFn), "%s.json", RAW[i]);
        if (headerValueSafe(rawFn)) {
            failf("[%s]: expected the raw filename to be unsafe -- the fuzz "
                  "case no longer proves anything", RAW[i]);
            return;
        }

        // Decision 1: the fallback comparison. Sanitized finds the active
        // profile and serializes what is LIVE; raw 404s an export that the
        // owner's own selector can ask for.
        TEST_ASSERT_TRUE(strcmp(clean, active) == 0);
        if (strcmp(RAW[i], active) == 0) {
            failf("[%s] should differ from the sanitized name", RAW[i]);
            return;
        }
    }

    // Whole-domain guarantee, not just the list above: for ANY byte an owner can
    // send, the sanitized filename is header-safe -- because nameCharKept()
    // excludes every unsafe byte. If that charset is ever widened (to allow '.'
    // or ' ' in names, say), this fails here rather than in a response.
    for (int b = 1; b < 256; b++) {
        char raw[8];
        snprintf(raw, sizeof(raw), "a%cb", (char)b);
        char fn[PROFILE_NAME_MAX + 8];
        exportFilename(fn, sizeof(fn), raw);
        if (!headerValueSafe(fn)) {
            failf("byte 0x%02X survives sanitizing into a header: [%s]", b, fn);
            return;
        }
    }

    // A name that sanitizes to NOTHING never reaches the header at all
    // (readProfile refuses it first), but the fallback must not turn it into the
    // active profile either: "" is not a name.
    char none[PROFILE_NAME_MAX + 1];
    TEST_ASSERT_FALSE(sanitizeProfileName(none, sizeof(none), "..."));
    TEST_ASSERT_FALSE(strcmp("", active) == 0);
}

// =============================================================================
// 10n. A boolean form arg must never silently INVERT (F-J)
// =============================================================================
// /api/channels takes four booleans -- enabled, bigEndian, signed, outSigned --
// and applyChannelArgs used to decide each one with
//
//     d.enabled = s.arg("enabled").toInt() != 0;
//
// String::toInt() is atol() (framework-arduinoespressif32,
// cores/esp32/WString.cpp:911), so every spelling that is not a leading decimal
// number answers 0 -- i.e. FALSE. "true", "on" and "yes" therefore set the field
// to false, while the handler's own comment promised the opposite and a bare
// HTML checkbox posts exactly "on". That broke the rule this whole file is built
// on (web_server.cpp:65: "a malformed value FAILS the request ... a typo must be
// visible, not applied"): a bool that could not be read was neither defaulted
// nor refused, it was applied INVERTED, with a 200 and a write to the profile
// file.
//
// Fixed by `acfc945` (parseBoolArg + the four call sites), so from here on this
// section is a REGRESSION test, in three parts:
//
//   * parseBoolArgSpec below is a TRANSCRIPTION of the shipped helper. Native
//     cannot link web_server.cpp (Arduino String, WebServer), so this half is a
//     mirror and cannot fail because of what the firmware does -- it pins the
//     contract, including the buffer bound, so a rewrite has something exact to
//     be checked against. The WIRE assertion is V17 in the device harness.
//   * test_bool_arg_helper_is_wired_in_the_handler (10o) closes the gap a mirror
//     leaves open: it reads src/web_server.cpp and fails if the real helper or
//     any of its four call sites stops matching what is claimed here.
//   * apiBoolPreFix is the arithmetic the fix replaced. It is kept, not deleted,
//     because it is what COMPUTES the cost of the inversion through the real
//     engine (4000 rpm-raw vs 0xA00F, 1000.0 vs 10243.75) instead of asserting
//     it by hand -- and because a revert would make the two disagree again.
//
// The codec is the reference for what a bool must do with an unusable spelling:
// test_bool_tolerance pins {"enabled":"false"} -> true, i.e. fall back to the
// DOCUMENTED value, never to false.

// The pre-fix handler arithmetic (`.toInt() != 0`). Not the shipped code any
// more; kept as the cost calculator and the vacuity guard's other half.
static bool apiBoolPreFix(const char* v) { return atol(v) != 0; }

// Transcription of web_server.cpp's parseBoolArg: a recognised spelling decides;
// anything else leaves the field at the value it already had (the codec default
// on add, the live value on update). `cur` is that incumbent value, which is why
// this signature cannot invert. The 8-byte buffer and the i+1 bound are copied
// deliberately -- they are the shipped bound, and 10o pins that they still are.
static bool parseBoolArgSpec(const char* v, bool cur) {
    char lower[8];
    size_t i = 0;
    for (; v[i] != '\0' && i + 1 < sizeof(lower); i++) {
        char c = v[i];
        lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
    }
    if (v[i] != '\0') return cur;                    // too long to be any of them
    lower[i] = '\0';

    if (!strcmp(lower, "1") || !strcmp(lower, "true") ||
        !strcmp(lower, "on") || !strcmp(lower, "yes")) return true;
    if (!strcmp(lower, "0") || !strcmp(lower, "false") ||
        !strcmp(lower, "off") || !strcmp(lower, "no")) return false;
    return cur;                                      // unusable: leave it alone
}

void test_channel_bool_args_never_invert(void) {
    static const char* const TRUTHY[] = {
        "1", "true", "TRUE", "True", "tRuE", "on", "ON", "oN", "yes", "YES", "Yes"
    };
    static const char* const FALSY[]  = {
        "0", "false", "FALSE", "False", "fAlSe", "off", "OFF", "Off", "no", "NO", "No"
    };
    // Nothing here is a boolean at all. The house rule allows refusing them or
    // leaving the field alone; it does not allow reading them as false. The
    // near-misses matter most: prefixes ("tru"), suffixes ("true1"), padding
    // (" 1", "1 ") -- every numeric arg on this endpoint tolerates surrounding
    // whitespace, a bool deliberately does not, and "leave it alone" is the only
    // answer that cannot corrupt a channel either way.
    static const char* const JUNK[]   = {
        "", " ", "  ", "maybe", "2x", "\t", "null", "yep", "tru", "true1", "truex",
        "ontario", "nope", "-1", "2", "01", "1.0", "0.0", " 1", "1 ", "+1", "y", "n",
        "TRUEX", "0x1", "enabled", "\n", "1;", "false ", "\"1\""
    };

    for (size_t i = 0; i < sizeof(TRUTHY) / sizeof(TRUTHY[0]); i++) {
        if (!parseBoolArgSpec(TRUTHY[i], false) || !parseBoolArgSpec(TRUTHY[i], true)) {
            failf("[%s] must read as true whatever the incumbent", TRUTHY[i]);
            return;
        }
    }
    for (size_t i = 0; i < sizeof(FALSY) / sizeof(FALSY[0]); i++) {
        if (parseBoolArgSpec(FALSY[i], false) || parseBoolArgSpec(FALSY[i], true)) {
            failf("[%s] must read as false whatever the incumbent", FALSY[i]);
            return;
        }
    }
    for (size_t i = 0; i < sizeof(JUNK) / sizeof(JUNK[0]); i++) {
        if (parseBoolArgSpec(JUNK[i], true) != true ||
            parseBoolArgSpec(JUNK[i], false) != false) {
            failf("[%s] is not a boolean and must leave the field alone", JUNK[i]);
            return;
        }
    }

    // The buffer bound, swept rather than spot-checked. lower[8] holds 7
    // characters plus the terminator, so length 7 is the last one that reaches
    // the strcmp ladder and length 8 must bail early -- both answer `cur`, so an
    // off-by-one either way is a behaviour change here and a stack write past
    // the buffer in the firmware. No token is longer than 5 ("false"), so
    // nothing legitimate is lost at the bound.
    {
        char pad[64];
        for (size_t n = 0; n <= 40; n++) {
            memset(pad, 'a', sizeof(pad));
            pad[n] = '\0';
            if (n == 0) continue;                    // the empty string is in JUNK
            if (parseBoolArgSpec(pad, true) != true ||
                parseBoolArgSpec(pad, false) != false) {
                failf("%zu-char non-token must leave the field alone", n);
                return;
            }
        }
        // A real token padded past the bound is still not that token.
        TEST_ASSERT_TRUE(parseBoolArgSpec("falsefal", true));    // 8 chars -> cur
        TEST_ASSERT_FALSE(parseBoolArgSpec("falsefal", false));
        TEST_ASSERT_TRUE(parseBoolArgSpec("yesyesyes", true));   // 9 chars -> cur
        TEST_ASSERT_FALSE(parseBoolArgSpec("yesyesyes", false));
        // ...and the longest real token is comfortably inside it.
        TEST_ASSERT_FALSE(parseBoolArgSpec("false", true));
        TEST_ASSERT_TRUE(parseBoolArgSpec("true", false));
    }

    // The defect, stated as the disagreement it is. If atol() ever starts
    // agreeing with the rule these cases stop proving anything, so fail loudly
    // rather than pass vacuously (10m's guard, same reason).
    static const char* const INVERTED[] = { "true", "TRUE", "on", "yes" };
    for (size_t i = 0; i < sizeof(INVERTED) / sizeof(INVERTED[0]); i++) {
        if (apiBoolPreFix(INVERTED[i]) == parseBoolArgSpec(INVERTED[i], false)) {
            failf("[%s]: atol() no longer disagrees -- this case is vacuous",
                  INVERTED[i]);
            return;
        }
        TEST_ASSERT_FALSE(apiBoolPreFix(INVERTED[i]));   // what the defect did
        TEST_ASSERT_TRUE(parseBoolArgSpec(INVERTED[i], false));
    }
    // ...and the spellings the page itself posts are unaffected either way, so
    // the fix provably cannot regress the UI (apply() sends v?1:0).
    TEST_ASSERT_EQUAL_INT((int)apiBoolPreFix("1"), (int)parseBoolArgSpec("1", false));
    TEST_ASSERT_EQUAL_INT((int)apiBoolPreFix("0"), (int)parseBoolArgSpec("0", true));
    TEST_ASSERT_EQUAL_INT((int)apiBoolPreFix("1"), (int)parseBoolArgSpec("1", true));
    TEST_ASSERT_EQUAL_INT((int)apiBoolPreFix("0"), (int)parseBoolArgSpec("0", false));

    // The anchor: the codec's answer to an unusable bool is the DOCUMENTED
    // value, not false. This is real linked behaviour, not a mirror, and it is
    // the contract the API is supposed to match.
    {
        const char* js = "{\"channels\":[" CH_BASE ",\"enabled\":\"true\"}]}";
        ProfileMeta m;
        ChannelDef  got[2];
        ProfileParseResult r = parseProfile(js, strlen(js), m, got, 2);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        TEST_ASSERT_TRUE(got[0].enabled);            // kept, not flipped to false
    }

    // What the inversion actually cost, through the real engine rather than a
    // claim. Seed 0 is RPM: 0x202, startBit 0, bitLength 16, BIG-endian, and
    // byte-aligned -- so `bigEndian=true` posted as a form arg produced a def
    // that validDef ACCEPTS. updateChannel took it, the profile file was
    // rewritten, and the gauge read a different number for the same bus bytes.
    ChannelDef be = nd2SeedChannel(0);
    TEST_ASSERT_TRUE(be.bigEndian);
    TEST_ASSERT_EQUAL_STRING("RPM", be.name);

    ChannelDef le = be;
    le.bigEndian = apiBoolPreFix("true");             // the defect, applied
    TEST_ASSERT_FALSE(le.bigEndian);
    TEST_ASSERT_TRUE(ChannelEngine::validDef(le));    // nothing refuses it

    // The fix, applied at the same call site, is a no-op on the same input.
    ChannelDef kept = be;
    kept.bigEndian = parseBoolArgSpec("true", kept.bigEndian);
    TEST_ASSERT_TRUE(kept.bigEndian);

    // docs/nd2-can-channels.md fixture: 0x0FA0 = 4000 raw = 1000 rpm.
    const uint8_t frame[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0x00, 0x00, 0x00 };
    int64_t rawBe = 0, rawLe = 0;
    TEST_ASSERT_TRUE(ChannelEngine::extractRaw(frame, 8, be, rawBe));
    TEST_ASSERT_TRUE(ChannelEngine::extractRaw(frame, 8, le, rawLe));
    TEST_ASSERT_EQUAL_INT64(4000, rawBe);
    TEST_ASSERT_EQUAL_INT64(0xA00F, rawLe);           // byte-swapped, still "valid"
    // 4000 * 0.25 is exact in binary, so == is the right comparison here.
    TEST_ASSERT_TRUE(ChannelEngine::computePhysical(be, rawBe) == 1000.0);
    if (ChannelEngine::computePhysical(le, rawLe) ==
        ChannelEngine::computePhysical(be, rawBe)) {
        failf("the two endiannesses agree on this frame -- fixture proves nothing");
        return;
    }

    // Same shape for `enabled`: the channel would stop emitting entirely, and
    // the save that follows persists the off state.
    TEST_ASSERT_TRUE(be.enabled);
    TEST_ASSERT_FALSE(apiBoolPreFix("on"));           // a bare checkbox posts "on"
    TEST_ASSERT_TRUE(parseBoolArgSpec("on", be.enabled));

    // And the add path: `d` carries the DOCUMENTED codec defaults before
    // applyChannelArgs runs, so an unusable spelling on add lands on the same
    // value a hand-written profile omitting the key would get. Read the defaults
    // out of the codec rather than restating them.
    {
        const char* js = "{\"channels\":[{\"sourceId\":514,\"bitLength\":16}]}";
        ProfileMeta m;
        ChannelDef  d[2];
        ProfileParseResult r = parseProfile(js, strlen(js), m, d, 2);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        // These four are what web_server.cpp's `add` arm memsets-then-sets.
        TEST_ASSERT_TRUE(d[0].enabled);
        TEST_ASSERT_TRUE(d[0].bigEndian);
        TEST_ASSERT_FALSE(d[0].isSigned);
        TEST_ASSERT_FALSE(d[0].outSigned);
        TEST_ASSERT_EQUAL_INT((int)d[0].enabled,
                              (int)parseBoolArgSpec("maybe", d[0].enabled));
        TEST_ASSERT_EQUAL_INT((int)d[0].bigEndian,
                              (int)parseBoolArgSpec("", d[0].bigEndian));
        TEST_ASSERT_EQUAL_INT((int)d[0].isSigned,
                              (int)parseBoolArgSpec("checked", d[0].isSigned));
        TEST_ASSERT_EQUAL_INT((int)d[0].outSigned,
                              (int)parseBoolArgSpec("\t", d[0].outSigned));
    }
}

// =============================================================================
// 10o. The mirror above must still be the shipped code (F-J regression pin)
// =============================================================================
// parseBoolArgSpec is a transcription, and a transcription cannot notice when
// the original changes. web_server.cpp does not link natively -- but it is a
// FILE, and the one thing a mirror cannot do for itself is check that the real
// code still says what it claims. So this reads the source and pins the two
// things a revert would have to touch:
//
//   1. the helper still recognises all eight tokens and still returns `cur` for
//      anything else -- and contains no toInt()/atol() arithmetic;
//   2. all four bool args still go through it, and none of them has an
//      `arg("x").toInt()` left anywhere in the file.
//
// This is a text pin, not a semantic one: it cannot prove the helper is correct
// (10n's mirror states that, V17 asserts it on the wire). It exists so that
// deleting the fix cannot leave this file passing. If the handler is refactored
// DELIBERATELY, both this test and the mirror must be updated with it -- that is
// the intended cost.
static char srcBuf[262144];

// __FILE__ is this test's path as the compiler saw it, so the project root is
// whatever precedes "test/". Try that, then the plain relative path (pio runs
// the native test binary from the project root), then a couple of parents.
// static, not stack: the winning path is RETURNED, and a stack array here is a
// dangling pointer the moment this returns -- gcc -O2 duly inlined the whole
// thing and folded the return to null, which read as "cannot read src/".
static char candPaths[4][512];
static size_t candCount;

static const char* slurpProjectFile(const char* rel, const char* marker,
                                    size_t* lenOut) {
    char (*cand)[512] = candPaths;
    size_t n = 0;
    const char* me  = __FILE__;
    const char* cut = strstr(me, "test/test_profile_codec/");
    if (cut && (size_t)(cut - me) + strlen(rel) < sizeof(cand[0])) {
        size_t pre = (size_t)(cut - me);
        memcpy(cand[n], me, pre);
        memcpy(cand[n] + pre, rel, strlen(rel) + 1);
        n++;
    }
    snprintf(cand[n++], sizeof(cand[0]), "%s", rel);
    snprintf(cand[n++], sizeof(cand[0]), "../%s", rel);
    snprintf(cand[n++], sizeof(cand[0]), "../../%s", rel);
    candCount = n;

    for (size_t i = 0; i < n; i++) {
        FILE* f = fopen(cand[i], "rb");
        if (!f) continue;
        size_t got = fread(srcBuf, 1, sizeof(srcBuf) - 1, f);
        bool   eof = feof(f) != 0;
        fclose(f);
        srcBuf[got] = '\0';
        // Whole file, and the real one: a truncated read or a stale copy in a
        // build directory would make every needle below meaningless.
        if (!eof || got == 0 || !strstr(srcBuf, marker)) continue;
        *lenOut = got;
        return cand[i];
    }
    return 0;
}

// Body of `sig`'s function: from its opening brace to the matching close.
static bool fnBody(const char* src, const char* sig, char* out, size_t outSz) {
    const char* p = strstr(src, sig);
    if (!p) return false;
    const char* brace = strchr(p, '{');
    if (!brace) return false;
    int depth = 0;
    const char* q = brace;
    for (; *q; q++) {
        if (*q == '{') depth++;
        else if (*q == '}' && --depth == 0) { q++; break; }
    }
    if (depth != 0) return false;
    size_t len = (size_t)(q - brace);
    if (len + 1 > outSz) return false;
    memcpy(out, brace, len);
    out[len] = '\0';
    return true;
}

// Whitespace-flattened copy. Pins a wrapped call by its WHOLE argument list
// without pinning the formatter's line breaks -- a needle that stops at the last
// argument on the first line silently stops checking the rest.
static bool squashWs(const char* src, char* out, size_t outSz) {
    size_t o  = 0;
    bool   ws = false;
    for (const char* p = src; *p; p++) {
        if (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') { ws = true; continue; }
        if (ws && o) { if (o + 1 >= outSz) return false; out[o++] = ' '; }
        ws = false;
        if (o + 1 >= outSz) return false;
        out[o++] = *p;
    }
    if (o >= outSz) return false;
    out[o] = '\0';
    return true;
}

// Every `src/*.cpp` DISCOVERED on disk. A census that names its own file list
// cannot see a call site added in a NEW file.
static size_t srcCppFiles(char out[][64], size_t maxOut) {
    char        pre0[512] = "";
    const char* me        = __FILE__;
    const char* cut       = strstr(me, "test/test_profile_codec/");
    if (cut && (size_t)(cut - me) < sizeof(pre0)) {
        size_t n = (size_t)(cut - me);
        memcpy(pre0, me, n);
        pre0[n] = '\0';
    }
    const char* pre[] = { pre0, "", "../", "../../" };
    for (size_t i = 0; i < sizeof(pre) / sizeof(pre[0]); i++) {
        char dir[600];
        snprintf(dir, sizeof(dir), "%ssrc", pre[i]);
        DIR* d = opendir(dir);
        if (!d) continue;
        size_t         n = 0;
        struct dirent* e;
        while ((e = readdir(d)) != 0) {
            size_t l = strlen(e->d_name);
            if (l < 5 || l >= 64 || strcmp(e->d_name + l - 4, ".cpp") != 0) continue;
            if (n < maxOut) snprintf(out[n], 64, "%s", e->d_name);
            n++;
        }
        closedir(d);
        if (n && n <= maxOut) return n;
    }
    return 0;
}

void test_bool_arg_helper_is_wired_in_the_handler(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/web_server.cpp",
                                        "DebugWebServer::handleApiChannelsPost",
                                        &srcLen);
    if (!path) {
        // Loud, never skipped: a pin that quietly stops reading the source is
        // worse than no pin. Run the native suite from the project root.
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/web_server.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    static char body[8192];
    if (!fnBody(srcBuf, "static bool parseBoolArg(", body, sizeof(body))) {
        failf("src/web_server.cpp (%s, %zu B) has no `static bool parseBoolArg(` "
              "-- F-J's fix was reverted or renamed; update 10n's mirror with it",
              path, srcLen);
        return;
    }

    // 1. the eight tokens, as quoted literals inside the helper itself
    static const char* const TOKENS[] = {
        "\"1\"", "\"true\"", "\"on\"", "\"yes\"",
        "\"0\"", "\"false\"", "\"off\"", "\"no\""
    };
    for (size_t i = 0; i < sizeof(TOKENS) / sizeof(TOKENS[0]); i++) {
        if (!strstr(body, TOKENS[i])) {
            failf("parseBoolArg no longer recognises %s -- 10n's mirror does",
                  TOKENS[i]);
            return;
        }
    }
    // The fall-through answer, pinned by position and not just by presence.
    // Replacing only the LAST `return cur;` with `return false;` re-creates F-J
    // exactly (junk DISABLES a channel on update) and leaves the other one --
    // the length bail -- in place, so "contains `return cur;`" passes a mutant
    // that matters. Both are required, and the last return in the body has to be
    // the incumbent one.
    {
        size_t nCur = 0;
        for (const char* p = strstr(body, "return cur"); p; p = strstr(p + 1, "return cur")) nCur++;
        if (nCur < 2) {
            failf("parseBoolArg has %zu `return cur` (want 2: the over-length bail "
                  "and the fall-through) -- an unreadable bool must leave the field "
                  "alone, which is the whole point of taking `cur`", nCur);
            return;
        }
        const char* last = 0;
        for (const char* p = strstr(body, "return "); p; p = strstr(p + 1, "return ")) last = p;
        if (!last || strncmp(last, "return cur", 10) != 0) {
            char got[48] = "(none)";
            if (last) snprintf(got, sizeof(got), "%.40s", last);
            failf("parseBoolArg's last return is `%s`, not `return cur` -- that is "
                  "F-J again: a spelling it cannot read decides the field", got);
            return;
        }
    }
    if (strstr(body, "toInt") || strstr(body, "atol")) {
        failf("parseBoolArg is doing toInt()/atol() arithmetic again (F-J)");
        return;
    }
    // The bound the mirror copies. `char lower[8]` and the i+1 guard are what
    // keep a long arg from writing past the buffer on the device.
    if (!strstr(body, "char lower[8]") || !strstr(body, "i + 1 < sizeof(lower)")) {
        failf("parseBoolArg's buffer bound changed -- re-derive 10n's length "
              "sweep against the new one");
        return;
    }

    // 2. all four call sites, and no surviving .toInt() on any of them
    static const char* const ARGS[] = { "enabled", "bigEndian", "signed", "outSigned" };
    for (size_t i = 0; i < sizeof(ARGS) / sizeof(ARGS[0]); i++) {
        char want[96], bad[96];
        snprintf(want, sizeof(want), "parseBoolArg(s.arg(\"%s\")", ARGS[i]);
        snprintf(bad,  sizeof(bad),  "arg(\"%s\").toInt()", ARGS[i]);
        if (!strstr(srcBuf, want)) {
            failf("`%s` no longer goes through parseBoolArg (looked for `%s`)",
                  ARGS[i], want);
            return;
        }
        if (strstr(srcBuf, bad)) {
            failf("`%s` still has a `%s` somewhere in web_server.cpp", ARGS[i], bad);
            return;
        }
    }

    // 3. F1's arg, which is the same defect on a FROZEN invariant: /api/can's
    //    listenOnly reached the field through toInt(), so atol("true")==0
    //    turned listen-only OFF -- into NVS and the profile file, where it wins
    //    at every boot -- with a 200. These sites take `server.arg(`, not the helper's `s.arg(`,
    //    so they need their own call shape; both patterns are pinned.
    //    `force` joins them (F-D): it is the last boolean form arg that reached a
    //    consent gate through toInt(), where force=true read as atol("true")==0
    //    = "no consent". Fail-safe, but a lie -- and leaving ONE arg out is how
    //    the house rule stops being a rule. Enumerated here so the pin is the
    //    rule rather than four remembered sites.
    static const char* const SRV_BOOL_ARGS[] = { "listenOnly", "force" };
    for (size_t i = 0; i < sizeof(SRV_BOOL_ARGS) / sizeof(SRV_BOOL_ARGS[0]); i++) {
        char want[96], bad[96];
        snprintf(want, sizeof(want), "parseBoolArg(server.arg(\"%s\")", SRV_BOOL_ARGS[i]);
        snprintf(bad,  sizeof(bad),  "arg(\"%s\").toInt()", SRV_BOOL_ARGS[i]);
        if (!strstr(srcBuf, want)) {
            failf("`%s` no longer goes through parseBoolArg (looked for `%s`) -- "
                  "that is F1: atol(\"true\") is 0", SRV_BOOL_ARGS[i], want);
            return;
        }
        if (strstr(srcBuf, bad)) {
            failf("`%s` still has a `%s` somewhere in web_server.cpp (F1)",
                  SRV_BOOL_ARGS[i], bad);
            return;
        }
    }

    // 4. bitrate is the numeric half of F1, and the one garbage value a range
    //    check cannot catch: toInt() answered 0 for "abc" and 0 IS a valid
    //    preset (125k), so a typo re-timed the CAN channel with a 200. It must
    //    go through the strict parser.
    if (!strstr(srcBuf, "parseU32Arg(server.arg(\"bitrate\")")) {
        failf("`bitrate` no longer goes through parseU32Arg -- atol() answers 0 "
              "for garbage and 0 is BITRATE_125K (F1)");
        return;
    }
    if (strstr(srcBuf, "arg(\"bitrate\").toInt()")) {
        failf("`bitrate` still has an arg(\"bitrate\").toInt() in web_server.cpp (F1)");
        return;
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 10p. begin()'s legacy-scratch phase, and the remove that used to be blind (G1)
// =============================================================================
// legacyScratchPlan() is the whole decision, so it is testable natively even
// though profiles.cpp needs FFat. G1 was the arm below returning "nothing to do"
// for a disk state the DEPLOYED firmware really produces: its writer is OPEN
// ~tmp.json -> write -> close -> remove(target) -> rename(~tmp, target) and it
// never writes ~old.json, so a power cut there leaves target ABSENT with
// ~tmp.json present -- which the old code then removed unconditionally, one line
// before seeding over the name.
//
// F-C: that scratch is NOT always complete. The writer opens ~tmp before it
// knows whether a target exists, so target-absent + ~tmp has two reachable
// shapes -- COMPLETE (crashed between close and rename: the owner's only copy)
// and PARTIAL (crashed mid-write, which with no target on disk means the
// first-boot seed write). The plan rescues both WITHOUT inspecting content, by
// decision: complete vs truncated needs a parse, never-auto-delete outranks a
// cosmetic banner, a truncated promote fails loadFromFile cleanly with the file
// KEPT, and in the only reachable partial cases that file never held owner data.
// The truth table below is unchanged by this correction -- only its justification
// text was wrong.
void test_legacy_scratch_plan_truth_table(void) {
    // All 16 rows, so no shape is left to inference.
    for (int h = 0; h < 2; h++) {
    for (int t = 0; t < 2; t++) {
    for (int o = 0; o < 2; o++) {
    for (int m = 0; m < 2; m++) {
        LegacyScratchOp got = legacyScratchPlan(h != 0, t != 0, o != 0, m != 0);
        LegacyScratchOp want;
        if (h || t)   want = LEGACY_NONE;       // phase-1 bytes are newer / file is there
        else if (o)   want = LEGACY_RESCUE_OLD;
        else if (m)   want = LEGACY_RESCUE_TMP;
        else          want = LEGACY_NONE;
        if (got != want) {
            failf("held=%d target=%d old=%d tmp=%d: plan %d, want %d",
                  h, t, o, m, (int)got, (int)want);
            return;
        }
    }}}}

    // THE row G1 named: nothing at the target, no ~old.json (no firmware in this
    // repo has ever written one), ~tmp.json = the owner's only copy -- or a
    // partial one, which this row deliberately cannot tell apart (see F-C above)
    // and rescues anyway. Anything other than a rescue here is the seed landing
    // on their tuning.
    TEST_ASSERT_EQUAL_INT((int)LEGACY_RESCUE_TMP,
                          (int)legacyScratchPlan(false, false, false, true));
    // Both present: prefer the moved-aside copy, matching rescueTarget()'s
    // preference for the per-target names. Unreachable from any deployed
    // firmware; documented so the priority is a decision, not an accident.
    TEST_ASSERT_EQUAL_INT((int)LEGACY_RESCUE_OLD,
                          (int)legacyScratchPlan(false, false, true, true));
    TEST_ASSERT_EQUAL_INT((int)LEGACY_RESCUE_OLD,
                          (int)legacyScratchPlan(false, false, true, false));
    // A held per-target copy outranks both legacy names, and a live target file
    // settles it whatever else is on disk.
    TEST_ASSERT_EQUAL_INT((int)LEGACY_NONE,
                          (int)legacyScratchPlan(true, false, true, true));
    TEST_ASSERT_EQUAL_INT((int)LEGACY_NONE,
                          (int)legacyScratchPlan(false, true, true, true));
    // Nothing on disk is a genuine first boot: no rescue, and begin() goes on to
    // seed. If this ever answered a rescue, first boot would rename a file that
    // does not exist and then refuse to seed.
    TEST_ASSERT_EQUAL_INT((int)LEGACY_NONE,
                          (int)legacyScratchPlan(false, false, false, false));

    // The plan is a decision, not a deletion: EVERY branch either renames a
    // scratch onto the target or does nothing. The unconditional remove is what
    // G1 was, so no input may map to "drop it".
    for (int i = 0; i < 16; i++) {
        LegacyScratchOp op = legacyScratchPlan(i & 8, i & 4, i & 2, i & 1);
        if (op != LEGACY_NONE && op != LEGACY_RESCUE_OLD && op != LEGACY_RESCUE_TMP) {
            failf("row %d produced an out-of-domain op (%d)", i, (int)op);
            return;
        }
    }
}

// =============================================================================
// 10q. ...and begin() must actually ROUTE through it (G1 regression pin)
// =============================================================================
// Same text-pin mechanism as 10o, second file: the truth table above is worth
// nothing if profiles.cpp goes back to deciding this inline. Two needles, both
// of which a revert has to touch: the call is there, and the unconditional
// `fsRemove(PROFILE_DIR "/~tmp.json")` -- the exact G1 statement -- is not.
void test_begin_routes_legacy_scratch_through_the_plan(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/profiles.cpp", "void Profiles::begin()",
                                        &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/profiles.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    if (!strstr(srcBuf, "legacyScratchPlan(")) {
        failf("profiles.cpp no longer calls legacyScratchPlan() -- begin()'s "
              "legacy-scratch arm is deciding inline again, and the truth table "
              "above stopped covering it (G1)");
        return;
    }
    // The blind remove, in every spelling this file uses for that path.
    static const char* const BLIND[] = {
        "fsRemove(PROFILE_DIR \"/~tmp.json\")",
        "FFat.remove(PROFILE_DIR \"/~tmp.json\")",
    };
    for (size_t i = 0; i < sizeof(BLIND) / sizeof(BLIND[0]); i++) {
        if (strstr(srcBuf, BLIND[i])) {
            failf("profiles.cpp has `%s` again -- under the deployed writer that "
                  "file can be the owner's sole complete copy (G1)", BLIND[i]);
            return;
        }
    }
    // The gate that replaced it: both legacy names are dropped only once the
    // target file is really there.
    if (!strstr(srcBuf, "if (fsExists(path)) { fsRemove(tmpPath); fsRemove(oldPath); }")) {
        failf("the gated legacy-scratch cleanup is gone from profiles.cpp -- a "
              "rescue that failed must leave the scratch for the next boot (G1)");
        return;
    }
    // And the writers can SEE a held legacy tmp: without this arm, a failed
    // tmp-rescue boot passes the consent gate and materializes the seed over the
    // name whose only copy is that scratch.
    if (!strstr(srcBuf, "PROFILE_DIR \"/~tmp.json\")")) {
        failf("scratchHeldAtPath() no longer looks at the legacy ~tmp.json (G1)");
        return;
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 10r. A backwards clamp means NO clamp (F7's tolerated-from-file convention)
// =============================================================================
// channel_engine clamps only when lo<hi, so lo>hi is "no clamp" -- deliberate
// tolerance for a hand-edited file, which is why the API door refuses the same
// pair instead (a swap there would silently drop a safety rail with a 200).
// Pinned as engine behaviour so the door's rule cannot drift away from what the
// engine actually does with the file it tolerates.
void test_backwards_clamp_is_no_clamp(void) {
    ChannelDef d = nd2SeedChannel(0);           // RPM: 0x202, 16-bit BE, scale 0.25
    d.clampLo = 5.0f;
    d.clampHi = 2.0f;
    TEST_ASSERT_TRUE(ChannelEngine::validDef(d));   // valid: ordering is not a rule

    const uint8_t frame[8] = { 0x0F, 0xA0, 0x08, 0xCA, 0x96, 0x00, 0x00, 0x00 };
    int64_t raw = 0;
    TEST_ASSERT_TRUE(ChannelEngine::extractRaw(frame, 8, d, raw));
    TEST_ASSERT_EQUAL_INT64(4000, raw);
    // 1000, not 5 and not 2: a backwards rail clamps nothing.
    TEST_ASSERT_TRUE(ChannelEngine::computePhysical(d, raw) == 1000.0);

    // Equal rails are the documented "no clamp" spelling and behave the same.
    d.clampLo = d.clampHi = 3.0f;
    TEST_ASSERT_TRUE(ChannelEngine::computePhysical(d, raw) == 1000.0);

    // The ordered pair still clamps, so the fixture is not vacuous.
    d.clampLo = 0.0f;
    d.clampHi = 500.0f;
    TEST_ASSERT_TRUE(ChannelEngine::computePhysical(d, raw) == 500.0);

    // And it survives the file round trip as written, in both orders -- the
    // engine's tolerance is only meaningful if the codec keeps the pair intact
    // (10l covers the general case; this is the F7 pair specifically).
    d.clampLo = 5.0f;
    d.clampHi = 2.0f;
    char buf[1024];
    size_t need = serializeProfile(nd2SeedMeta(), &d, 1, buf, sizeof(buf));
    ProfileMeta rm;
    ChannelDef  rg[2];
    ProfileParseResult rr = parseProfile(buf, need, rm, rg, 2);
    TEST_ASSERT_TRUE(rr.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)rr.nChannels);
    TEST_ASSERT_TRUE(bitsEqual(5.0f, rg[0].clampLo));
    TEST_ASSERT_TRUE(bitsEqual(2.0f, rg[0].clampHi));
    TEST_ASSERT_TRUE(ChannelEngine::computePhysical(rg[0], raw) == 1000.0);
}

// =============================================================================
// 10s. parseU32Arg: the NUMERIC half of the same defect (F1), unpinned until now
// =============================================================================
// Stage 3 mutation-tested the cycle-3 fix delta and found this hole: with the
// whole trailing-garbage refusal DELETED from web_server.cpp's parseU32Arg, and
// again with the `end == p` refusal deleted, and again with base 0 changed to
// base 10, the suite stayed 88/88 green. Every 400-door the cycle-3 fix installed
// -- bitrate, cap, off, len, index, pid -- is that one helper, and 10o only pins
// that the CALL SITES name it. So "abc" reading as 0 could come back silently,
// which is F1 exactly: 0 is BITRATE_125K, the one value a range check cannot
// catch, so a typo re-times the CAN channel with a 200.
//
// Same three-part shape as 10n/10o above: a transcription (native cannot link
// web_server.cpp), the pre-fix arithmetic kept as the cost calculator, and a
// source pin (10t) so the transcription cannot drift away from the original.

// The pre-fix handler arithmetic (`.toInt()`), kept for what it COMPUTES.
static uint32_t apiU32PreFix(const char* v) { return (uint32_t)atol(v); }

// Transcription of web_server.cpp's parseU32Arg. strtoull with base 0 (so hex
// CAN ids keep working), the u32 bound, and -- the part that carries the whole
// house rule -- a refusal when anything but trailing blanks follows the number.
static bool parseU32ArgSpec(const char* v, uint32_t& out) {
    if (v[0] == '\0') return false;             // String::length() == 0
    const char* p = v;
    char* end = 0;
    unsigned long long val = strtoull(p, &end, 0);
    if (end == p || val > 0xFFFFFFFFULL) return false;
    while (*end == ' ' || *end == '\t') end++;
    if (*end != '\0') return false;
    out = (uint32_t)val;
    return true;
}

// The five presets, mirrored. 10t pins the count against include/usb8dev.h.
enum { BITRATE_COUNT_MIRROR = 5 };

// Transcription of handleApiCanPost's bitrate door: 400 refuses the whole
// request, 200 applies `outPreset`. An absent arg keeps the live value (the
// present-preserving contract I2 validation established).
static int canBitrateDoorSpec(bool hasArg, const char* v, uint32_t live,
                              uint32_t& outPreset) {
    outPreset = live;
    if (!hasArg) return 200;
    uint32_t br = 0;
    if (!parseU32ArgSpec(v, br) || br >= (uint32_t)BITRATE_COUNT_MIRROR) return 400;
    outPreset = br;
    return 200;
}

void test_u32_arg_never_reads_garbage_as_zero(void) {
    // Nothing here is a number. Under the house rule every one of them must FAIL
    // its request; the defect being pinned is any of them arriving as a value.
    static const char* const JUNK[] = {
        "", "abc", "0abc", "abc0", "12abc", "1.5", "1,5", "0x", "x1", "-", "+",
        "-1", "-5", "-0x10", "4294967296", "99999999999999999999", "1e3", "0b",
        " ", "\t", "1 2", "1;", "1\n", "1%", "\"1\"", "true", "null", "one"
    };
    for (size_t i = 0; i < sizeof(JUNK) / sizeof(JUNK[0]); i++) {
        uint32_t got = 0xDEADBEEF;
        if (parseU32ArgSpec(JUNK[i], got)) {
            failf("parseU32Arg accepted %s as %u -- garbage must fail the request, "
                  "not arrive as a value (F1)", JUNK[i], (unsigned)got);
            return;
        }
        // ...and it must not have touched the caller's variable either: every
        // door reads its incumbent into that slot first (bitrate, cap, off).
        if (got != 0xDEADBEEF) {
            failf("parseU32Arg wrote %u into out on a refused parse of %s -- the "
                  "callers pre-load the live value there", (unsigned)got, JUNK[i]);
            return;
        }
    }

    // What a real number must still do, including the tolerances the shipped
    // helper documents: base 0 (hex CAN ids), a leading '+', and surrounding
    // blanks. If any of these regressed, the Channels page's own hex sourceId
    // and the /can whitelist would start 400ing.
    struct { const char* v; uint32_t want; } OK[] = {
        { "0", 0 }, { "1", 1 }, { "4", 4 }, { "255", 255 }, { "+5", 5 },
        { "0x202", 0x202 }, { "0X202", 0x202 }, { "514", 514 }, { "010", 8 },
        { " 2", 2 }, { "2 ", 2 }, { " 2 ", 2 }, { "2\t", 2 },
        { "4294967295", 4294967295u }
    };
    for (size_t i = 0; i < sizeof(OK) / sizeof(OK[0]); i++) {
        uint32_t got = 0;
        if (!parseU32ArgSpec(OK[i].v, got) || got != OK[i].want) {
            failf("parseU32Arg(%s) -> %u, want %u", OK[i].v, (unsigned)got,
                  (unsigned)OK[i].want);
            return;
        }
    }

    // THE F1 row, computed rather than asserted: for every junk spelling the
    // pre-fix arithmetic answered 0, and 0 is a VALID preset (125k) -- so the
    // old door returned 200 and re-timed the bus. That is why a range check
    // could not save it and the parse had to become strict.
    for (size_t i = 0; i < sizeof(JUNK) / sizeof(JUNK[0]); i++) {
        if (apiU32PreFix(JUNK[i]) != 0) continue;       // e.g. "-1", "12abc"
        uint32_t dummy = 0;
        if (parseU32ArgSpec(JUNK[i], dummy)) {
            failf("vacuity guard: %s no longer discriminates the fix from "
                  "atol()", JUNK[i]);
            return;
        }
        TEST_ASSERT_TRUE(apiU32PreFix(JUNK[i]) < (uint32_t)BITRATE_COUNT_MIRROR);
    }

    // Documented, accepted quirk (LOW, no behavioural risk): strtoull wraps a
    // negative, so "-0" reads as 0 and a 21-digit negative can name any u32
    // (-18446744073709551615 -> 1). The reachable value SET is identical to what
    // the positive spellings reach and every door still range-checks it, so this
    // is a strictness wart, not a hole. Pinned so it stays a known one.
    uint32_t w = 0;
    TEST_ASSERT_TRUE(parseU32ArgSpec("-0", w));
    TEST_ASSERT_EQUAL_UINT32(0, w);
    TEST_ASSERT_TRUE(parseU32ArgSpec("-18446744073709551615", w));
    TEST_ASSERT_EQUAL_UINT32(1, w);

    // Measured host/target divergence, asserted only where it is portable: base
    // 0 means strtoull's prefix set is the C library's, and glibc >= 2.38 takes
    // C23's binary "0b1" while the device's newlib stops at the 'b' and the
    // trailing-garbage refusal fires. Both answers obey the house rule -- a
    // refusal, or a number the door still range-checks -- so what is pinned is
    // that it can never become a silent 0. ("0b" alone is refused by both, and
    // it is in JUNK above.)
    {
        uint32_t b = 0xDEADBEEF;
        if (parseU32ArgSpec("0b1", b)) {
            TEST_ASSERT_EQUAL_UINT32(1, b);     // parsed as binary, not as 0
        } else {
            TEST_ASSERT_EQUAL_UINT32(0xDEADBEEF, b);
        }
    }
}

void test_bitrate_door_refuses_garbage(void) {
    const uint32_t live = 2;                    // BITRATE_500K, the device default
    uint32_t got = 0;

    // Absent: present-preserving, no write. (I2 validation pinned this and the
    // Channels UI depends on it -- a partial POST must not re-time the bus.)
    TEST_ASSERT_EQUAL_INT(200, canBitrateDoorSpec(false, "", live, got));
    TEST_ASSERT_EQUAL_UINT32(live, got);

    // Every valid preset applies.
    for (uint32_t p = 0; p < (uint32_t)BITRATE_COUNT_MIRROR; p++) {
        char v[8];
        snprintf(v, sizeof(v), "%u", (unsigned)p);
        TEST_ASSERT_EQUAL_INT(200, canBitrateDoorSpec(true, v, live, got));
        TEST_ASSERT_EQUAL_UINT32(p, got);
    }

    // Out of range and unreadable both 400 -- and, the point of F1, both leave
    // the preset at the LIVE value, so a refused request cannot re-time the bus.
    static const char* const BAD[] = {
        "5", "6", "99", "255", "4294967295", "abc", "", "0abc", "-1", "1.5",
        "500000", "500k", "0x5", "true"
    };
    for (size_t i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) {
        got = 0xFFFF;
        int st = canBitrateDoorSpec(true, BAD[i], live, got);
        if (st != 400) {
            failf("bitrate=%s answered %d, want 400 (applied preset %u)", BAD[i],
                  st, (unsigned)got);
            return;
        }
        if (got != live) {
            failf("bitrate=%s was refused but the preset moved to %u -- a 400 "
                  "must be a whole-request no-op", BAD[i], (unsigned)got);
            return;
        }
    }

    // And the cost of the old door, computed: every spelling above that atol()
    // read as 0 would have been APPLIED, as 125k, with a 200 -- on a 500k bus.
    size_t silent = 0;
    for (size_t i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) {
        uint32_t pre = apiU32PreFix(BAD[i]);
        if (pre < (uint32_t)BITRATE_COUNT_MIRROR && pre != live) silent++;
    }
    TEST_ASSERT_TRUE(silent >= 6);              // "abc", "", "0abc", "0x5", ...
}

// =============================================================================
// 10t. ...and the real parseU32Arg still is what 10s transcribes
// =============================================================================
// The three mutants that were silent are all INSIDE the helper's body, where
// 10o's call-site needles cannot see them. So this pins the body itself, plus
// the range check it feeds and the preset count the mirror hardcodes.
void test_u32_arg_helper_is_wired_in_the_handler(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/web_server.cpp",
                                        "DebugWebServer::handleApiCanPost", &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/web_server.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    static char body[4096];
    if (!fnBody(srcBuf, "static bool parseU32Arg(", body, sizeof(body))) {
        failf("src/web_server.cpp (%s, %zu B) has no `static bool parseU32Arg(` -- "
              "every numeric 400-door goes through it; update 10s's mirror", path,
              srcLen);
        return;
    }

    // Each needle is one mutant that stayed green in stage 3's mutation run.
    struct { const char* needle; const char* why; } MUST[] = {
        { "strtoull(p, &end, 0)",
          "base 0 is what makes 0x202 a hex CAN id; base 10 breaks the page's "
          "own sourceId field, base 16 changes every decimal arg" },
        { "end == p",
          "without it strtoull's 0-for-nothing answer arrives as a VALUE -- "
          "\"abc\" as bitrate 0 is F1 itself" },
        { "0xFFFFFFFFULL",
          "the u32 bound; it is also what refuses \"-1\" (strtoull wraps)" },
        { "if (*end != '\\0') return false;",
          "the trailing-garbage refusal: \"0abc\" must not read as 0" },
    };
    for (size_t i = 0; i < sizeof(MUST) / sizeof(MUST[0]); i++) {
        if (!strstr(body, MUST[i].needle)) {
            failf("parseU32Arg no longer contains `%s` -- %s", MUST[i].needle,
                  MUST[i].why);
            return;
        }
    }
    if (strstr(body, "toInt") || strstr(body, "atol")) {
        failf("parseU32Arg is doing toInt()/atol() arithmetic again (F1)");
        return;
    }

    // The range check the door adds on top, and the doors that must use the
    // helper. `index` covers /api/wifi delete+move (F8): garbage there acted on
    // entry 0, the network the device prefers.
    if (!strstr(srcBuf, "br >= (uint32_t)BITRATE_COUNT")) {
        failf("the bitrate range check is gone -- parseU32Arg alone accepts any "
              "u32, and only 0..4 are presets (F1)");
        return;
    }
    static const char* const DOORS[] = { "bitrate", "index", "pid" };
    for (size_t i = 0; i < sizeof(DOORS) / sizeof(DOORS[0]); i++) {
        char want[96];
        snprintf(want, sizeof(want), "parseU32Arg(server.arg(\"%s\")", DOORS[i]);
        if (!strstr(srcBuf, want)) {
            failf("`%s` no longer goes through parseU32Arg (looked for `%s`)",
                  DOORS[i], want);
            return;
        }
    }

    // 10s hardcodes five presets. Pin that against the enum itself: the needle
    // is BITRATE_1000K immediately followed by BITRATE_COUNT, so adding a sixth
    // preset fails here instead of silently making the mirror's range check
    // narrower than the firmware's.
    size_t hdrLen = 0;
    const char* hdr = slurpProjectFile("include/usb8dev.h", "enum BitratePreset",
                                       &hdrLen);
    if (!hdr) {
        failf("cannot read include/usb8dev.h -- 10s's BITRATE_COUNT_MIRROR is "
              "unpinned without it");
        return;
    }
    if (!strstr(srcBuf, "BITRATE_1000K,\n    BITRATE_COUNT")) {
        failf("the BitratePreset enum changed shape -- re-derive 10s's "
              "BITRATE_COUNT_MIRROR (%d) from it", (int)BITRATE_COUNT_MIRROR);
        return;
    }
    printf("      [pinned against %s + %s]\n", path, hdr);
}

// =============================================================================
// 10u. The other three cycle-3 doors native cannot execute (F2, F7, F9, F10)
// =============================================================================
// These live in handlers (WebServer + FFat), so their behaviour is a device
// check. What CAN be checked here is that they still exist: each one is a
// review finding whose whole cost was a destructive 200, and a revert must not
// leave this suite green. Text pins, with the same deliberate refactor cost as
// 10o/10q.
void test_new_api_doors_stay_wired(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/web_server.cpp",
                                        "DebugWebServer::handleApiProfileImport",
                                        &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/web_server.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    struct { const char* needle; const char* why; } DOORS[] = {
        { "s.hasArg(\"clampLo\") || s.hasArg(\"clampHi\")",
          "F7: swapping a channel's clamp pair reads as NO CLAMP to the engine, "
          "so the API door is the only thing stopping a 200 from silently "
          "removing a safety rail" },
        { "d.clampLo > d.clampHi",
          "F7: the ordering test itself (10r pins what the engine does with the "
          "pair the door refuses)" },
        { "server.hasArg(\"name\") && !profileNameFits(rawName.c_str())",
          "F9: the sanitizer TRUNCATES, so an over-long export name would serve "
          "some other profile's bytes under the name the caller asked for" },
        { "at->outPid != want",
          "F10: idx is positional and positions shift on delete, so without the "
          "pid fence a stale page edits a different channel and gets a 200" },
        { "\\\"stale\\\":true",
          "F10: the response shape the page reloads on" },
    };
    for (size_t i = 0; i < sizeof(DOORS) / sizeof(DOORS[0]); i++) {
        if (!strstr(srcBuf, DOORS[i].needle)) {
            failf("`%s` is gone from web_server.cpp -- %s", DOORS[i].needle,
                  DOORS[i].why);
            return;
        }
    }

    // F2 guards a FROZEN invariant (listen-only), and it guards it in two
    // places: the import that auto-applies and the activate that applies. One
    // needle would pass with either half deleted.
    size_t nNeed = 0;
    for (const char* p = strstr(srcBuf, "\\\"need\\\":\\\"allowNormal\\\""); p;
         p = strstr(p + 1, "\\\"need\\\":\\\"allowNormal\\\"")) nNeed++;
    if (nNeed < 2) {
        failf("%zu allowNormal consent refusals in web_server.cpp (want 2: import "
              "and activate) -- a profile carrying listenOnly:false must never "
              "take the bridge off listen-only silently (F2)", nNeed);
        return;
    }
    // Both must read the LIVE adapter state, not the profile's or NVS's copy.
    if (!strstr(srcBuf, "usb8dev.isListenOnly() && !pm.listenOnly") ||
        !strstr(srcBuf, "if (pr.ok && !pm.listenOnly)")) {
        failf("the allowNormal gates no longer compare the candidate profile "
              "against LIVE listen-only state (F2)");
        return;
    }

    // F-E: the pid fence cannot see a PROFILE switch (two profiles routinely
    // both put BASE+0 at index 0), so a stale page could edit -- or, with
    // force=1, take over the file of -- a table it never showed. The profile
    // fence and the shape the page reloads on:
    if (!strstr(srcBuf, "server.hasArg(\"prof\") && server.arg(\"prof\") != "
                        "String(profiles.activeName())")) {
        failf("the `prof` fence is gone from handleApiChannelsPost -- outPid "
              "alone does not fence a profile switch (F-E)");
        return;
    }
    // ...and it must come BEFORE the force-consent gate, or a stale force takes
    // over the new profile's file before anything checks which profile it is.
    {
        const char* fence = strstr(srcBuf, "server.hasArg(\"prof\")");
        const char* gate  = strstr(srcBuf, "if (channelsWriteBlocked()) return;");
        if (!fence || !gate || fence > gate) {
            failf("the `prof` fence no longer precedes channelsWriteBlocked() -- "
                  "a stale page's force=1 must not take over the file it never "
                  "showed (F-E)");
            return;
        }
    }
    // The page has to SEND it, or the fence is dead code.
    if (!strstr(srcBuf, "'&prof='+encodeURIComponent(ACTIVE)")) {
        failf("the channels page no longer pins its profile onto /api/channels "
              "posts -- the server-side `prof` fence never fires (F-E)");
        return;
    }

    // F-A: the clamp is only visible to the owner if the page can compare what
    // the FILE asked for against what the adapter is doing. Additive key + the
    // divergence text on the page that edits profiles.
    if (!strstr(srcBuf, "\\\"profileListenOnly\\\":")) {
        failf("generateChannelsJSON no longer reports profileListenOnly -- a "
              "clamped profile becomes invisible on the page that edits it (F-A)");
        return;
    }
    if (!strstr(srcBuf, "d.profileListenOnly===false&&d.listenOnly===true")) {
        failf("the page no longer surfaces the listen-only clamp divergence (F-A)");
        return;
    }

    // F-G: reset restores the seed's outMul/outBytes/outSigned, so it re-encodes
    // -- the one such path whose confirm did not carry apply()'s warning.
    if (!strstr(srcBuf, "the RaceChrono SETUP TEXT reverts")) {
        failf("Reset's confirm no longer warns that the verified default also "
              "restores the OUTPUT ENCODING (F-G, decision 8)");
        return;
    }
    // F-F: lowest-free pid assignment is kept, so the reuse hazard is documented
    // where the owner meets it.
    if (!strstr(srcBuf, "Deleting a channel frees its PID")) {
        failf("the PID-reuse gotcha is gone from the channels page -- assignment "
              "is lowest-free, so a deleted PID comes back on the next add (F-F)");
        return;
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 10u. The listen-only choke point (F-A)
// =============================================================================
// A profile file must NEVER be able to take the adapter out of listen-only on
// its own. Door-by-door gating kept getting wider -- rename and duplicate apply
// nothing now but are live at the next boot; activate's door skips on a read
// failure while rescueTarget() can materialize a file it never saw; I4's SD card
// is a door with no API at all -- so the rule moved to the point of application
// and became one pure function. The standing consent record is NVS (written only
// by /api/can's strictly-parsed listenOnly); the per-request consent is
// allowNormal=1, mediated by a 409 the owner answered.
void test_effective_listen_only_truth_table(void) {
    // All 8 rows, so no shape is left to inference.
    for (int p = 0; p < 2; p++) {
    for (int i = 0; i < 2; i++) {
    for (int a = 0; a < 2; a++) {
        bool got  = effectiveListenOnly(p != 0, i != 0, a != 0);
        bool want = (p != 0) || ((i != 0) && (a == 0));
        if (got != want) {
            failf("profileLo=%d incumbentLo=%d allowNormal=%d: got %d, want %d",
                  p, i, a, (int)got, (int)want);
            return;
        }
    }}}

    // THE clamp: the file asks for normal mode, the incumbent is listening, and
    // no request carried consent. This is the boot row for a hostile or
    // hand-copied profile arriving by rename, duplicate, rescue or SD card.
    TEST_ASSERT_TRUE(effectiveListenOnly(false, true, false));
    // The consented take-over: same file, owner answered the 409.
    TEST_ASSERT_FALSE(effectiveListenOnly(false, true, true));
    // The incumbent is already in normal mode (the owner's /api/can record), so
    // there is no transition to gate -- and the clamp must not invent one, or a
    // profile switch would silently re-arm listen-only under a running session.
    TEST_ASSERT_FALSE(effectiveListenOnly(false, false, false));
    TEST_ASSERT_FALSE(effectiveListenOnly(false, false, true));
    // A profile may ALWAYS tighten, consent or not: the safe direction is free.
    TEST_ASSERT_TRUE(effectiveListenOnly(true, false, true));
    TEST_ASSERT_TRUE(effectiveListenOnly(true, true, true));
    TEST_ASSERT_TRUE(effectiveListenOnly(true, false, false));
    TEST_ASSERT_TRUE(effectiveListenOnly(true, true, false));

    // Consent is never sufficient on its own -- it only unlocks the incumbent's
    // permission. Sweeping it across both other inputs states that as a
    // property: allowNormal alone can never turn a listen-only REQUEST into
    // normal mode.
    for (int i = 0; i < 2; i++) {
        TEST_ASSERT_TRUE(effectiveListenOnly(true, i != 0, true));
    }
}

// =============================================================================
// 10u-bis. The clamp has to survive a ROLLBACK, so it gets written back (I4)
// =============================================================================
// effectiveListenOnly() is a RAM decision, and RAM does not survive a downgrade:
// every firmware built before the clamp applies the file's listenOnly
// unconditionally, so a file still saying listenOnly:false is a bus-ACK waiting
// for the next automatic rollback. listenOnlyConvergeNeeded() decides whether to
// write the clamp INTO the file, and it is deliberately narrow -- a rewrite is a
// destructive act on the owner's document, so three of the four inputs are there
// to refuse it.
//
// Exhaustive over all 4 booleans x the skip count, because every false-positive
// row here is a profile file the firmware edits without being asked.
void test_listen_only_converge_truth_table(void) {
    for (int loaded = 0; loaded < 2; loaded++) {
        for (int skipped = 0; skipped < 3; skipped++) {
            for (int fileLo = 0; fileLo < 2; fileLo++) {
                for (int effLo = 0; effLo < 2; effLo++) {
                    bool got = listenOnlyConvergeNeeded(loaded != 0, (uint8_t)skipped,
                                                        fileLo != 0, effLo != 0);
                    bool want = (loaded != 0) && skipped == 0 && fileLo == 0 && effLo != 0;
                    char msg[128];
                    snprintf(msg, sizeof(msg),
                             "loaded=%d skipped=%d fileLo=%d effLo=%d -> %d, want %d",
                             loaded, skipped, fileLo, effLo, (int)got, (int)want);
                    TEST_ASSERT_EQUAL_MESSAGE(want, got, msg);
                }
            }
        }
    }

    // The one row that says yes: a file asking for normal mode that the clamp
    // refused, with nothing in the file the rewrite could destroy.
    TEST_ASSERT_TRUE(listenOnlyConvergeNeeded(true, 0, false, true));

    // ...and the four reasons to refuse, spelled out.
    // No file loaded: the built-in seed is running, there is nothing to write to.
    TEST_ASSERT_FALSE(listenOnlyConvergeNeeded(false, 0, false, true));
    // Unparsed channels: the live table is a SUBSET of the file, so re-serializing
    // it would drop the owner's rejected channels and every unknown key. The RAM
    // clamp holds instead -- layered, not replaced.
    TEST_ASSERT_FALSE(listenOnlyConvergeNeeded(true, 1, false, true));
    // The file already asks for listen-only: nothing to converge.
    TEST_ASSERT_FALSE(listenOnlyConvergeNeeded(true, 0, true, true));
    // The clamp did NOT fire (a consented session): the file legitimately holds
    // the owner's choice, and rewriting it would overwrite that consent. This is
    // the row that makes /api/can listenOnly=0 stick.
    TEST_ASSERT_FALSE(listenOnlyConvergeNeeded(true, 0, false, false));

    // Property: converge implies the clamp fired on a fully-parsed file. Stated
    // against effectiveListenOnly directly so the two cannot drift apart -- the
    // only way to converge is a file requesting normal mode against a
    // listen-only incumbent with no consent.
    for (int inc = 0; inc < 2; inc++) {
        for (int allow = 0; allow < 2; allow++) {
            bool eff = effectiveListenOnly(false, inc != 0, allow != 0);
            bool cv  = listenOnlyConvergeNeeded(true, 0, false, eff);
            TEST_ASSERT_EQUAL(inc != 0 && allow == 0, cv);
        }
    }
}

// =============================================================================
// 10v. ...and profiles.cpp must ROUTE through it, with the flag honestly set
// =============================================================================
// Same text-pin mechanism as 10q. Two separate reverts are pinned here:
//   * F-A: the clamp is wired into applyCanParams (the ONE path from profile
//     state to the adapter) and activate threads the caller's consent to it. A
//     truth table nothing calls proves nothing.
//   * F-B: writeProfileBytes must not clear _fileLoaded before a write that can
//     fail. The buggy shape ENDED with `return fsWriteAtomic(...)` and cleared
//     unconditionally above it; the fixed one captures ok first. On a 99.4%-full
//     FFat the failure arms are reachable at will, and a false clear makes
//     /status say "builtin", raises the unparsed banner, 409s every edit and
//     stops setCanParams persisting -- the bitrate-silently-reverts failure the
//     flag exists to prevent.
void test_profiles_routes_through_the_clamp_and_gates_the_clear(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/profiles.cpp", "void Profiles::begin()",
                                        &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/profiles.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    // F-A wiring.
    if (!strstr(srcBuf, "effectiveListenOnly(")) {
        failf("profiles.cpp no longer calls effectiveListenOnly() -- a profile "
              "file can take the adapter out of listen-only again (F-A)");
        return;
    }
    if (!strstr(srcBuf, "void Profiles::applyCanParams(bool allowNormal)")) {
        failf("applyCanParams no longer takes the consent flag -- the clamp has "
              "nothing to decide with (F-A)");
        return;
    }
    if (!strstr(srcBuf, "applyCanParams(allowNormal)")) {
        failf("activate() no longer threads its consent into applyCanParams() -- "
              "either the 409 doors became unanswerable or the clamp is bypassed "
              "(F-A)");
        return;
    }
    // The clamp must be computed from the LIVE adapter mode, not from the meta
    // it is deciding about (which would make it a no-op).
    if (!strstr(srcBuf, "effectiveListenOnly(_meta.listenOnly, usb8dev.isListenOnly(),")) {
        failf("the clamp no longer compares the profile's request against the "
              "LIVE adapter mode (F-A)");
        return;
    }

    // F-B: the buggy tail, in the only spelling it had.
    if (strstr(srcBuf, "return fsWriteAtomic")) {
        failf("profiles.cpp has `return fsWriteAtomic` again -- writeProfileBytes "
              "is clearing _fileLoaded before a write that can fail (F-B)");
        return;
    }
    if (!strstr(srcBuf, "if (strcmp(clean, _active) == 0 && (ok || !fsExists(path))) "
                        "_fileLoaded = false;")) {
        failf("writeProfileBytes' success-gated _fileLoaded clear is gone -- a "
              "failed write with the target intact must leave the flag alone, and "
              "a swap that left NO file must clear it (F-B)");
        return;
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 10w. Boot applies the profile through the clamp, not around it (F-A)
// =============================================================================
// setup() used to push the file's params straight at the driver
// (usb8dev.setCanParams(profiles.bitratePreset(), profiles.listenOnly())), which
// is the door no API can gate: a listenOnly:false file that arrived by rename,
// duplicate, rescue or a hand-copied SD card was applied unconditionally at every
// boot. Boot carries no per-request consent, so it must pass allowNormal=false
// and let the clamp decide.
void test_boot_applies_profile_params_through_the_clamp(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/main.cpp", "void setup()", &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/main.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    if (!strstr(srcBuf, "profiles.applyCanParams(false)")) {
        failf("setup() no longer applies profile CAN params through the clamp "
              "with allowNormal=false (F-A)");
        return;
    }
    if (strstr(srcBuf, "usb8dev.setCanParams(profiles.")) {
        failf("setup() is pushing profile params straight at the driver again -- "
              "that is the ungated boot door F-A closed (F-A)");
        return;
    }
    // The NVS apply must still come FIRST: it is the incumbent the clamp reads.
    {
        const char* nvs = strstr(srcBuf, "usb8dev.setCanParams(settings.canBitrate()");
        const char* prof = strstr(srcBuf, "profiles.applyCanParams(false)");
        if (!nvs || !prof || nvs > prof) {
            failf("the NVS CAN params no longer precede the profile apply -- the "
                  "clamp would read an unset incumbent (F-A)");
            return;
        }
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 10x. The CLAMPED value is what reaches the driver, and only three doors do
// =============================================================================
// Stage-3 hostile QA found 10v/10w insufficient. They pin that the clamp is
// DEFINED, that applyCanParams takes the consent flag, that activate threads it,
// and that effectiveListenOnly reads the live adapter mode -- but nothing pinned
// what applyCanParams then HANDS to the driver. Proven, not argued: mutating
//
//     usb8dev.setCanParams(p, lo);   ->   usb8dev.setCanParams(p, _meta.listenOnly);
//
// leaves every one of those needles intact (`lo` is still computed, just
// discarded) and passed all 95 tests, while restoring the whole of F-A: the
// file's unclamped request goes straight onto the adapter at every boot. That
// is the entire bug, green.
//
// Two pins, both scoped to the function body rather than the file:
//   1. the clamped local -- and NOT the meta -- is the second argument;
//   2. a CENSUS of `usb8dev.setCanParams(` across src/. There are exactly three
//      appliers and each is a known consented door. This is the one that has to
//      survive I4/I5: an SD card or a logger task that learns to set CAN params
//      is a door with no API and no review, and the census fails loudly the
//      first time a fourth one appears.
void test_the_clamped_value_is_what_reaches_the_driver(void) {
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/profiles.cpp", "void Profiles::begin()",
                                        &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/profiles.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }

    static char body[4096];
    if (!fnBody(srcBuf, "void Profiles::applyCanParams(bool allowNormal)",
                body, sizeof(body))) {
        failf("src/profiles.cpp has no `void Profiles::applyCanParams(bool "
              "allowNormal)` body -- the listen-only choke point was renamed or "
              "removed (F-A)");
        return;
    }
    // The load-bearing line. `lo` is the output of effectiveListenOnly(); the
    // meta is its INPUT, and applying the input is the bug.
    if (!strstr(body, "usb8dev.setCanParams(p, lo);")) {
        failf("applyCanParams no longer hands the CLAMPED value to the driver -- "
              "computing `lo` and then applying something else is F-A restored "
              "with the clamp left in as decoration (F-A)");
        return;
    }
    if (strstr(body, "usb8dev.setCanParams(p, _meta.listenOnly)")) {
        failf("applyCanParams is applying the profile's RAW request again -- that "
              "is the unclamped boot door F-A closed (F-A)");
        return;
    }
    // The early return must compare the CLAMPED value too: comparing the raw
    // meta against the adapter would skip the apply in exactly the state the
    // clamp exists for.
    if (!strstr(body, "lo == usb8dev.isListenOnly()")) {
        failf("applyCanParams' no-op check no longer compares the CLAMPED value "
              "against the adapter -- it would decide on the raw request (F-A)");
        return;
    }
    // The CONSENT argument -- the clamp is only a clamp if the caller's consent
    // is what feeds it. The call wraps, so a needle built from the first line
    // stops immediately before `allowNormal` and a hard-coded third argument
    // walks through every check above with `lo` still computed and applied.
    // Flattened, so the whole argument list is pinned and reflowing it is free.
    static char flat[4096];
    if (!squashWs(body, flat, sizeof(flat))) {
        failf("applyCanParams' body does not fit the flatten buffer -- the "
              "consent argument cannot be pinned (F-A)");
        return;
    }
    if (!strstr(flat, "effectiveListenOnly(_meta.listenOnly, "
                      "usb8dev.isListenOnly(), allowNormal)")) {
        failf("applyCanParams no longer computes the clamp from (profile request, "
              "live adapter mode, CALLER CONSENT) -- the third argument IS the "
              "clamp, and hard-coding it restores the whole of F-A: a "
              "listenOnly:false file reaching the adapter by rename, duplicate, "
              "rescue or a hand-copied SD card (F-A)");
        return;
    }
    if (strstr(flat, "usb8dev.isListenOnly(), true)")) {
        failf("applyCanParams hard-codes consent to true -- a profile file alone "
              "could then take the bridge out of listen-only and ACK on the car's "
              "powertrain bus (F-A)");
        return;
    }

    // The census. Every applier of CAN params in the firmware -- taken over
    // src/*.cpp as ENUMERATED ON DISK, because the whole point is to catch a
    // door nobody declared. Naming the three files instead would pass a fourth
    // applier dropped into a new one, which is the shape I4's SD backend has.
    static char files[64][64];
    size_t      nFiles = srcCppFiles(files, sizeof(files) / sizeof(files[0]));
    if (nFiles == 0) {
        failf("cannot enumerate src/*.cpp -- the setCanParams census cannot be "
              "taken, and an untaken census is not evidence (F-A)");
        return;
    }
    struct { const char* file; const char* who; } KNOWN[] = {
        { "main.cpp",       "boot applies the NVS record (the incumbent the clamp reads)" },
        { "profiles.cpp",   "applyCanParams -- the clamped profile door" },
        { "web_server.cpp", "/api/can -- the owner's explicit door, which writes NVS" },
    };
    size_t total = 0;
    for (size_t i = 0; i < nFiles; i++) {
        char rel[80];
        snprintf(rel, sizeof(rel), "src/%s", files[i]);
        size_t flen = 0;
        if (!slurpProjectFile(rel, "", &flen)) {
            failf("cannot read %s whole -- the setCanParams census cannot be taken",
                  rel);
            return;
        }
        size_t n = 0;
        for (const char* p = strstr(srcBuf, "usb8dev.setCanParams("); p;
             p = strstr(p + 1, "usb8dev.setCanParams(")) n++;
        if (n == 0) continue;
        const char* who = 0;
        for (size_t k = 0; k < sizeof(KNOWN) / sizeof(KNOWN[0]); k++) {
            if (strcmp(files[i], KNOWN[k].file) == 0) who = KNOWN[k].who;
        }
        if (!who) {
            failf("%s pushes CAN params straight at the driver (%zu call site(s)) -- "
                  "a NEW applier must route through Profiles::applyCanParams() so the "
                  "listen-only clamp decides. That is the door F-A closed, and an "
                  "applier in a file with no API (an SD card, a writer task) is the "
                  "worst version of it (F-A)", rel, n);
            return;
        }
        if (n != 1) {
            failf("%s has %zu `usb8dev.setCanParams(` call(s), want 1 (%s) (F-A)",
                  rel, n, who);
            return;
        }
        total += n;
    }
    if (total != 3) {
        failf("firmware has %zu `usb8dev.setCanParams(` applier(s) across %zu "
              "src/*.cpp, want exactly 3 -- main.cpp (boot/NVS incumbent), "
              "profiles.cpp (clamped), web_server.cpp (/api/can). A door was "
              "added or removed (F-A)", total, nFiles);
        return;
    }
    TEST_ASSERT_EQUAL_UINT32(3, (uint32_t)total);
    printf("      [3 CAN-param appliers over %zu src/*.cpp, all consented doors]\n",
           nFiles);
}

// =============================================================================
// 10y. `force` guards two DESTRUCTIVE doors, so its spelling set is exact (F-D)
// =============================================================================
// F-D converted the last two raw boolean form args to parseBoolArg:
// channelsWriteBlocked() (take over a file whose unparsed channels are then
// LOST) and the import overwrite gate (overwrite an existing profile). 10o pins
// that the conversion happened; nothing pinned what it CHANGED, and for a
// destructive consent that delta is the whole risk. Computed here against both
// the shipped mirror and the arithmetic it replaced, so the two-way change is
// stated rather than discovered later:
//
//   * WIDENED (new consent spellings): "true"/"on"/"yes" + case variants. atol()
//     read them as 0, so they were silent REFUSALS; now they consent. This is
//     the house rule (10n) and the direction that needs the loudest test,
//     because it is destructive.
//   * NARROWED (no longer consent): "2", "-1", "01", "1.0", "1abc" -- anything
//     atol() read as a non-zero number. These now refuse. Fail-safe (a refusal
//     to destroy) and no shipped client sends them: the page sends force=1 and
//     the docs say force=1.
//
// Absent stays a refusal in both worlds, which is the property that actually
// protects the owner's file, so it is asserted separately and first.
void test_force_consent_spellings_are_exact(void) {
    // The incumbent at BOTH force doors is false: no arg means no consent.
    TEST_ASSERT_FALSE(parseBoolArgSpec("", false));

    static const char* const CONSENT[] = {
        "1", "true", "TRUE", "True", "on", "ON", "yes", "YES", "yEs"
    };
    for (size_t i = 0; i < sizeof(CONSENT) / sizeof(CONSENT[0]); i++) {
        if (!parseBoolArgSpec(CONSENT[i], false)) {
            failf("force=%s must be consent -- the house rule (10n) says every "
                  "boolean form arg reads the same spellings (F-D)", CONSENT[i]);
            return;
        }
    }

    // Explicit refusals and unreadable junk both leave the door shut, because
    // the incumbent is false. A destructive action must never happen by typo.
    static const char* const REFUSE[] = {
        "0", "false", "off", "no", "NO",            // explicit
        "2", "-1", "01", "1.0", "1abc", "yes please", "", " ", "please",
        "truex", "onn", "yesyesyesyes"              // over-length bail
    };
    for (size_t i = 0; i < sizeof(REFUSE) / sizeof(REFUSE[0]); i++) {
        if (parseBoolArgSpec(REFUSE[i], false)) {
            failf("force=\"%s\" must NOT be consent -- it would overwrite a "
                  "profile, or take over a file whose unparsed channels are then "
                  "lost, on a spelling nobody typed deliberately (F-D)",
                  REFUSE[i]);
            return;
        }
    }

    // The delta against the arithmetic F-D replaced, asserted in both
    // directions so a revert to `.toInt() != 0` cannot pass this test quietly.
    static const char* const WIDENED[]  = { "true", "on", "yes" };
    for (size_t i = 0; i < sizeof(WIDENED) / sizeof(WIDENED[0]); i++) {
        TEST_ASSERT_FALSE(apiBoolPreFix(WIDENED[i]));            // was a refusal
        TEST_ASSERT_TRUE(parseBoolArgSpec(WIDENED[i], false));   // now consent
    }
    static const char* const NARROWED[] = { "2", "-1", "01", "1.0", "1abc" };
    for (size_t i = 0; i < sizeof(NARROWED) / sizeof(NARROWED[0]); i++) {
        TEST_ASSERT_TRUE(apiBoolPreFix(NARROWED[i]));            // was consent
        TEST_ASSERT_FALSE(parseBoolArgSpec(NARROWED[i], false)); // now refuses
    }

    // ...and both doors must actually be calling it. 10o's SRV_BOOL_ARGS pins
    // "force" as a listed bool; this pins the two call SITES, which is what
    // makes the spelling set above describe the shipped behaviour.
    size_t      srcLen = 0;
    const char* path = slurpProjectFile("src/web_server.cpp",
                                        "DebugWebServer::handleApiProfileImport",
                                        &srcLen);
    if (!path) {
        for (size_t i = 0; i < candCount; i++) printf("      tried: %s\n", candPaths[i]);
        failf("cannot read src/web_server.cpp whole (%zu paths tried, printed above)",
              candCount);
        return;
    }
    size_t nForce = 0;
    for (const char* p = strstr(srcBuf, "parseBoolArg(server.arg(\"force\"), false)"); p;
         p = strstr(p + 1, "parseBoolArg(server.arg(\"force\"), false)")) nForce++;
    if (nForce != 2) {
        failf("%zu parsed `force` doors in web_server.cpp, want 2 (channel write "
              "consent + import overwrite) -- a raw toInt() force reads \"true\" "
              "as a refusal and \"2\" as consent (F-D)", nForce);
        return;
    }
    if (strstr(srcBuf, "server.arg(\"force\").toInt()")) {
        failf("web_server.cpp is doing toInt() on `force` again (F-D)");
        return;
    }
    printf("      [pinned against %s, %zu B]\n", path, srcLen);
}

// =============================================================================
// 11. Seed table accessors
// =============================================================================
void test_seed_table_and_meta(void) {
    TEST_ASSERT_EQUAL_UINT32(12, (uint32_t)nd2SeedCount());

    ProfileMeta m = nd2SeedMeta();
    TEST_ASSERT_EQUAL_STRING(PROFILE_DEFAULT_NAME, m.name);
    TEST_ASSERT_EQUAL_UINT16(500, m.canBitrateKbps);
    TEST_ASSERT_TRUE(m.listenOnly);                     // safety default

    for (size_t i = 0; i < nd2SeedCount(); i++) {
        ChannelDef d = nd2SeedChannel(i);
        TEST_ASSERT_TRUE(ChannelEngine::validDef(d));
        TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)i, d.outPid);
        TEST_ASSERT_TRUE(d.name[0] != '\0');
        TEST_ASSERT_TRUE(d.unit[0] != '\0');
    }

    // Out of range must be safe and self-rejecting, not undefined.
    ChannelDef over = nd2SeedChannel(nd2SeedCount());
    TEST_ASSERT_FALSE(ChannelEngine::validDef(over));
    ChannelDef way = nd2SeedChannel((size_t)-1);
    TEST_ASSERT_FALSE(ChannelEngine::validDef(way));

    // The seed must be serializable and re-loadable -- it is what first boot
    // writes to the filesystem.
    buildSeedJson();
    TEST_ASSERT_TRUE(GOOD_LEN < 4096);                  // ~3 KB, well under MAX_JSON
    TEST_ASSERT_NOT_NULL(strstr(GOOD, "\"name\":\"mazda_nd2\""));
    TEST_ASSERT_NOT_NULL(strstr(GOOD, "\"listenOnly\":true"));
    TEST_ASSERT_NOT_NULL(strstr(GOOD, "\"canBitrate\":500"));
}

// =============================================================================
// 12. Clamps survive the round trip exactly (I3 gave Steering a +/-600 rail)
// =============================================================================
void test_clamp_round_trip_exact(void) {
    int si = nd2SeedIndexForName("Steering");
    TEST_ASSERT_TRUE(si >= 0);
    ChannelDef st = nd2SeedChannel((size_t)si);
    TEST_ASSERT_TRUE(bitsEqual(-600.0f, st.clampLo));
    TEST_ASSERT_TRUE(bitsEqual(600.0f,  st.clampHi));

    // The whole seed table, through a save/load cycle: every clamp must come
    // back bit-identical, or a reboot would quietly widen someone's rail.
    buildSeedJson();
    ProfileMeta m;
    static ChannelDef got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(GOOD, GOOD_LEN, m, got,
                                        ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)nd2SeedCount(), (uint32_t)r.nChannels);
    for (size_t i = 0; i < r.nChannels; i++) {
        ChannelDef want = nd2SeedChannel(i);
        if (!bitsEqual(want.clampLo, got[i].clampLo) ||
            !bitsEqual(want.clampHi, got[i].clampHi)) {
            failf("%s clamps drifted: [%.9g,%.9g] -> [%.9g,%.9g]",
                  want.name, (double)want.clampLo, (double)want.clampHi,
                  (double)got[i].clampLo, (double)got[i].clampHi);
            return;
        }
    }

    // Arbitrary hand-set rails round-trip too, including the inverted form
    // that means "no clamp".
    static const struct { float lo, hi; } RAILS[] = {
        { -600.0f, 600.0f }, { 0.0f, 100.0f }, { -0.5f, 0.5f },
        { 1.0f / 3.0f, 2.0f / 3.0f }, { 5.0f, 5.0f }, { 10.0f, -10.0f },
    };
    for (size_t i = 0; i < sizeof(RAILS) / sizeof(RAILS[0]); i++) {
        ChannelDef d = nd2SeedChannel(0);
        d.clampLo = RAILS[i].lo;
        d.clampHi = RAILS[i].hi;
        char buf[1024];
        size_t need = serializeProfile(nd2SeedMeta(), &d, 1, buf, sizeof(buf));
        ProfileMeta rm;
        ChannelDef  rg[2];
        ProfileParseResult rr = parseProfile(buf, need, rm, rg, 2);
        TEST_ASSERT_TRUE(rr.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)rr.nChannels);
        if (!bitsEqual(d.clampLo, rg[0].clampLo) ||
            !bitsEqual(d.clampHi, rg[0].clampHi)) {
            failf("rail [%.9g,%.9g] came back [%.9g,%.9g]",
                  (double)d.clampLo, (double)d.clampHi,
                  (double)rg[0].clampLo, (double)rg[0].clampHi);
            return;
        }
    }
}

// =============================================================================
// I3 stage 3 -- hostile QA pass
// =============================================================================

// Profiles::MAX_JSON. include/profiles.h pulls in FFat/Arduino, so the budget is
// restated here rather than included; if one moves, this test is the tripwire.
static const size_t PROFILE_MAX_JSON = 16 * 1024;

// F2's discriminator. Profiles::loadFromFile keeps the CURRENT table (at boot,
// the verified seed) when a document parses but every channel in it was
// rejected, and accepts an empty table when the file legitimately has none. That
// rule is keyed entirely off (ok, nChannels, nSkipped), so the three shapes --
// legally empty / all rejected / malformed document -- must stay distinguishable
// from each other. Collapsing any two of them either empties the engine on a
// typo or ignores a real empty profile.
void test_empty_vs_all_rejected_discriminator(void) {
    ProfileMeta m;
    ChannelDef  got[8];

    // 1. legally empty: a raw-forward-only profile. ok, nothing kept, nothing skipped.
    static const char* EMPTY[] = {
        "{\"name\":\"x\"}",                        // no channels key at all
        "{\"name\":\"x\",\"channels\":[]}",        // explicit empty array
        "{\"name\":\"x\",\"channels\":null}",      // null means absent
    };
    for (size_t i = 0; i < sizeof(EMPTY) / sizeof(EMPTY[0]); i++) {
        ProfileParseResult r = parseProfile(EMPTY[i], strlen(EMPTY[i]), m, got, 8);
        if (!r.ok || r.nChannels != 0 || r.nSkipped != 0) {
            failf("empty form %zu: ok=%d kept=%u skipped=%u (want 1/0/0)", i,
                  (int)r.ok, (unsigned)r.nChannels, (unsigned)r.nSkipped);
            return;
        }
    }

    // 2. all rejected: the DOCUMENT is fine, every channel in it is not.
    const char* allBad =
        "{\"name\":\"x\",\"channels\":["
        "{\"sourceId\":514,\"bitLength\":99},"                    // out of range
        "{\"sourceId\":514},"                                     // bitLength required
        "{\"bitLength\":8},"                                      // sourceId required
        "{\"sourceId\":514,\"bitLength\":8,\"scale\":\"lots\"},"   // present but wrong
        "{\"sourceId\":514,\"bitLength\":32,\"startBit\":40},"     // reads past 64 bits
        "7]}";                                                    // not even an object
    ProfileParseResult r = parseProfile(allBad, strlen(allBad), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(6, (uint32_t)r.nSkipped);

    // 3. malformed document: a different fallback path, and it must not look
    //    like either of the two above.
    static const char* BROKEN[] = {
        "{\"channels\":{}}",        // present but not an array
        "{\"channels\":7}",
        "{\"channels\":\"[]\"}",
        "not json",
        "[]",                       // top level is not an object
        "{",
        "",
    };
    for (size_t i = 0; i < sizeof(BROKEN) / sizeof(BROKEN[0]); i++) {
        r = parseProfile(BROKEN[i], strlen(BROKEN[i]), m, got, 8);
        if (r.ok) {
            failf("broken form %zu ('%s') parsed as ok", i, BROKEN[i]);
            return;
        }
        TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nChannels);
    }

    // 4. one survivor is NOT the collapse case -- the good channel loads and the
    //    bad one is merely counted (this is the path that must keep working).
    const char* oneGood =
        "{\"channels\":[{\"sourceId\":514,\"bitLength\":99},"
        "{\"sourceId\":514,\"bitLength\":16},"
        "{\"sourceId\":514,\"bitLength\":0}]}";
    r = parseProfile(oneGood, strlen(oneGood), m, got, 8);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)r.nSkipped);
    TEST_ASSERT_EQUAL_UINT8(16, got[0].bitLength);
    assertAcceptedDefsSane(got, r.nChannels, "one survivor");
}

// A full 32-channel table with every string at its cap has to fit the profile
// write budget. If it does not, /api/channels lets an owner build a table the
// firmware can never persist -- edits apply live, "saved":false every time, and
// the whole thing vanishes on reboot. Cheaper to assert than to discover.
void test_full_table_within_json_budget(void) {
    static ChannelDef defs[ChannelEngine::MAX_CHANNELS];
    ProfileMeta m = nd2SeedMeta();
    memset(m.name, 'p', sizeof(m.name) - 1);
    m.name[sizeof(m.name) - 1] = '\0';

    for (size_t i = 0; i < ChannelEngine::MAX_CHANNELS; i++) {
        ChannelDef d;
        memset(&d, 0, sizeof(d));
        memset(d.name, 'n', sizeof(d.name) - 1);
        memset(d.unit, 'u', sizeof(d.unit) - 1);
        d.enabled   = true;
        d.sourceId  = 0x1FFFFFFFUL;          // widest id, widest decimal form
        d.startBit  = 32;
        d.bitLength = 32;
        d.bigEndian = true;
        d.isSigned  = true;
        d.scale     = -1.0f / 3.0f;          // 11 significant chars in %.9g
        d.offset    = -123456.789f;
        d.clampLo   = -FLT_MAX / 3.0f;
        d.clampHi   =  FLT_MAX / 3.0f;
        d.outMul    = 1.0f / 7.0f;
        d.outBytes  = 4;
        d.outSigned = true;
        d.outPid    = CHANNEL_PID_BASE + (uint32_t)i;
        TEST_ASSERT_TRUE(ChannelEngine::validDef(d));
        defs[i] = d;
    }

    size_t need = serializeProfile(m, defs, ChannelEngine::MAX_CHANNELS, 0, 0);
    TEST_ASSERT_TRUE(need > 0);
    if (need + 1 > PROFILE_MAX_JSON) {
        failf("a full %u-channel table needs %zu bytes; Profiles::MAX_JSON is %zu, "
              "so writeProfileFile() would refuse to save it",
              (unsigned)ChannelEngine::MAX_CHANNELS, need, PROFILE_MAX_JSON);
        return;
    }

    // measure == fill, and the text is exactly as long as it claims
    static char buf[PROFILE_MAX_JSON];
    size_t got = serializeProfile(m, defs, ChannelEngine::MAX_CHANNELS, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)need, (uint32_t)got);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)need, (uint32_t)strlen(buf));

    // ...and it loads back as a full, sane table with nothing dropped
    ProfileMeta rm;
    static ChannelDef rg[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(buf, got, rm, rg, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)ChannelEngine::MAX_CHANNELS, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nSkipped);
    TEST_ASSERT_FALSE(r.pidAutoAssigned);
    assertAcceptedDefsSane(rg, r.nChannels, "max table");
    assertDecodeIdentical(defs, rg, r.nChannels, "max table round trip");
}

// The actual I3 device story, run host-side: seed -> add a channel -> tune a
// formula -> delete a channel -> saveActive() -> reboot -> loadFromFile(). What
// must survive is not just the numbers but the synthetic PIDs, because those are
// what the owner mapped to gauges in RaceChrono.
void test_crud_then_save_load_identical(void) {
    ChannelEngine e;
    e.seedMazdaNd2();

    // add, exactly as handleApiChannelsPost's "add" branch builds it
    ChannelDef add;
    memset(&add, 0, sizeof(add));
    snprintf(add.name, sizeof(add.name), "tmpX");
    add.enabled   = true;
    add.bigEndian = true;
    add.sourceId  = 0x123;
    add.bitLength = 8;
    add.scale     = 1.0f;
    add.outMul    = 1.0f;
    add.outBytes  = 2;
    add.outPid    = 0;                       // auto-assigned
    TEST_ASSERT_TRUE(e.addChannel(add));
    const uint32_t addedPid = e.channel(e.channelCount() - 1)->outPid;
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_PID_BASE + (uint32_t)nd2SeedCount(), addedPid);

    // tune RPM x2 -- the fix_plan's device check, done here in fixture form
    ChannelDef rpm = *e.channel(0);
    const uint32_t rpmPid = rpm.outPid;
    rpm.scale = 0.5f;
    TEST_ASSERT_TRUE(e.updateChannel(0, rpm));
    TEST_ASSERT_EQUAL_UINT32(rpmPid, e.channel(0)->outPid);

    // delete a channel in the middle (BrakePos, index 5)
    TEST_ASSERT_EQUAL_STRING("BrakePos", e.channel(5)->name);
    TEST_ASSERT_TRUE(e.removeChannel(5));

    // saveActive(): serialize the LIVE table
    static ChannelDef live[ChannelEngine::MAX_CHANNELS];
    size_t n = e.channelCount();
    for (size_t i = 0; i < n; i++) live[i] = *e.channel(i);

    static char json[PROFILE_MAX_JSON];
    ProfileMeta m    = nd2SeedMeta();
    size_t      need = serializeProfile(m, live, n, json, sizeof(json));
    TEST_ASSERT_TRUE(need > 0);
    TEST_ASSERT_TRUE(need + 1 < sizeof(json));

    // reboot: loadFromFile()
    ProfileMeta rm;
    static ChannelDef back[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(json, need, rm, back, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)n, (uint32_t)r.nChannels);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)r.nSkipped);
    TEST_ASSERT_FALSE(r.pidAutoAssigned);        // every pid was written explicitly

    // the tuned formula came back, and the RaceChrono mapping did not move
    TEST_ASSERT_EQUAL_UINT32(rpmPid, back[0].outPid);
    TEST_ASSERT_TRUE(bitsEqual(0.5f, back[0].scale));

    bool foundAdded = false, foundDeleted = false;
    for (uint8_t i = 0; i < r.nChannels; i++) {
        if (strcmp(back[i].name, "tmpX") == 0) {
            foundAdded = true;
            TEST_ASSERT_EQUAL_UINT32(addedPid, back[i].outPid);
        }
        if (strcmp(back[i].name, "BrakePos") == 0) foundDeleted = true;
    }
    TEST_ASSERT_TRUE(foundAdded);
    TEST_ASSERT_FALSE(foundDeleted);

    // the strongest form: both tables transmit byte-identical frames
    assertDecodeIdentical(live, back, n, "crud save/load");

    // and a second save is a fixed point, so repeated API edits cannot drift the
    // file a little further every time
    static char json2[PROFILE_MAX_JSON];
    size_t need2 = serializeProfile(rm, back, r.nChannels, json2, sizeof(json2));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)need, (uint32_t)need2);
    TEST_ASSERT_EQUAL_STRING(json, json2);
}

// =============================================================================
// Source pins: the listen-only converge and its consent call sites
// =============================================================================
// Both live in profiles.cpp/main.cpp, which need FFat and cannot compile here,
// so they are pinned against the source, the same way F-A/F-J/G1 are above.
// -----------------------------------------------------------------------------

// Comments removed, string literals kept. A pin that greps a function body for
// a call site is satisfied by a COMMENT that merely mentions the call: deleting
// `profiles.task();` from loop() left the line above it reading "profiles.task()
// does nothing unless a converge is armed", and the pin stayed green. Found by
// mutation -- every body-level needle below now searches code.
//
// (The census counts above do not need this: a comment there inflates a count
// and fails LOUDLY, which is the harmless direction.)
static bool stripComments(const char* src, char* out, size_t outSz) {
    size_t o = 0;
    enum { CODE, LINE_C, BLOCK_C, IN_STR, IN_CHR } st = CODE;
    for (const char* p = src; *p; p++) {
        char c = *p, n = p[1];
        switch (st) {
            case CODE:
                if (c == '/' && n == '/') { st = LINE_C;  p++; continue; }
                if (c == '/' && n == '*') { st = BLOCK_C; p++; continue; }
                if (c == '"')  st = IN_STR;
                else if (c == '\'') st = IN_CHR;
                break;
            case LINE_C:
                if (c != '\n') continue;
                st = CODE;
                break;
            case BLOCK_C:
                if (c == '*' && n == '/') { st = CODE; p++; }
                continue;
            case IN_STR:
            case IN_CHR:
                if (c == '\\' && n) {
                    if (o + 2 >= outSz) return false;
                    out[o++] = c;
                    out[o++] = n;
                    p++;
                    continue;
                }
                if ((st == IN_STR && c == '"') || (st == IN_CHR && c == '\'')) st = CODE;
                break;
        }
        if (o + 1 >= outSz) return false;
        out[o++] = c;
    }
    if (o >= outSz) return false;
    out[o] = '\0';
    return true;
}

// fnBody + stripComments + squashWs, which is what every pin below wants.
static bool fnCode(const char* src, const char* sig, char* out, size_t outSz) {
    static char raw[16384];
    static char bare[16384];
    if (!fnBody(src, sig, raw, sizeof(raw)))    return false;
    if (!stripComments(raw, bare, sizeof(bare))) return false;
    return squashWs(bare, out, outSz);
}

// The statement `needle` sits in: back to the previous `;`, `{` or `}`. Used to
// ask whether a call is GUARDED, which counting occurrences cannot answer -- a
// call left in place behind a condition that can never be true keeps every
// substring pin green while the behaviour is gone.
static bool stmtOf(const char* flat, const char* needle, char* out, size_t outSz) {
    const char* n = strstr(flat, needle);
    if (!n) return false;
    const char* s = n;
    while (s > flat && s[-1] != ';' && s[-1] != '{' && s[-1] != '}') s--;
    const char* e = strchr(n, ';');
    if (!e) e = n + strlen(n);
    while (*s == ' ') s++;
    size_t len = (size_t)(e - s);
    if (len + 1 > outSz) return false;
    memcpy(out, s, len);
    out[len] = '\0';
    return true;
}

// ⛔ THE PIN STANDARD (cycle 3). The stage-4 review defeated five pins by
// leaving every needle in place and disabling the behaviour around it: `|| true`
// on a return, `&& false` on an if, `if (false)` around a call, `= 5000` in
// front of a `= 500` needle. Every one of those survives CONTAINMENT and dies to
// EQUALITY, so the rule from here on is: assert that a required statement is
// EXACTLY this text and that it begins where a statement begins.
//
// `stmt` must appear in `flat` (squashed, comment-stripped source) preceded by a
// statement boundary -- `;`, `{` or `}` -- which is what kills the brace-less
// `if (false) <stmt>` wrap: there the preceding character is `)`. The braced
// form of the same trick is killed globally instead, by
// test_no_disabled_code_tokens_in_src.
static bool hasStmt(const char* flat, const char* stmt) {
    size_t n = strlen(stmt);
    for (const char* p = strstr(flat, stmt); p; p = strstr(p + 1, stmt)) {
        const char* b = p;
        while (b > flat && b[-1] == ' ') b--;
        if (b == flat || b[-1] == ';' || b[-1] == '{' || b[-1] == '}') {
            (void)n;
            return true;
        }
    }
    return false;
}

// The FULL text of the first `call` in `flat`, from the callee name through its
// matching close paren. Pins a call by its whole argument list as WRITTEN --
// which is what "the gate is its arguments" actually means, and what a
// per-argument denylist could never say (a denylist of `true`/`false` passes
// `usb8dev.isListenOnly() && false`).
static bool callText(const char* flat, const char* call, char* out, size_t outSz) {
    const char* c = strstr(flat, call);
    if (!c) return false;
    const char* p = strchr(c, '(');
    if (!p) return false;
    int depth = 0;
    for (; *p; p++) {
        if (*p == '(') depth++;
        else if (*p == ')') { if (--depth == 0) { p++; break; } }
    }
    if (depth != 0) return false;
    size_t n = (size_t)(p - c);
    if (n + 1 > outSz) return false;
    memcpy(out, c, n);
    out[n] = '\0';
    return true;
}

// Blank out the CONTENTS of every C++ raw string literal, in place semantics:
// `R"raw(<anything>)raw"` becomes `R"raw()raw"`. web_server.cpp's pages are
// megabyte-class raw strings full of `//` (URLs, JS comments) and quotes, and
// stripComments has no raw-string state -- so a census over that file could
// desynchronise and count needles inside HTML, or miss code after one. The
// direction of the bug is a false FAIL, not a coverage hole, but a census that
// can lie either way is not a census. Run BEFORE stripComments.
static bool stripRawStrings(const char* src, char* out, size_t outSz) {
    size_t o = 0;
    for (const char* p = src; *p; ) {
        // R"delim( ... )delim"  -- delim is up to 16 chars, no spaces/parens.
        if (*p == 'R' && p[1] == '"') {
            const char* d = p + 2;
            char delim[20];
            size_t dn = 0;
            while (*d && *d != '(' && dn < sizeof(delim) - 1) delim[dn++] = *d++;
            if (*d == '(') {
                delim[dn] = '\0';
                char close[24];
                snprintf(close, sizeof(close), ")%s\"", delim);
                const char* end = strstr(d + 1, close);
                if (end) {
                    size_t keep = (size_t)(d - p) + 1;          // R"delim(
                    size_t tail = strlen(close);
                    if (o + keep + tail + 1 >= outSz) return false;
                    memcpy(out + o, p, keep);
                    o += keep;
                    memcpy(out + o, close, tail);
                    o += tail;
                    p = end + tail;
                    continue;
                }
            }
        }
        if (o + 1 >= outSz) return false;
        out[o++] = *p++;
    }
    if (o >= outSz) return false;
    out[o] = '\0';
    return true;
}

// Count `needle` across every src/*.cpp ENUMERATED ON DISK, over COMMENT-STRIPPED
// source, recording which files hold it. Enumerated, not named: a hardcoded file
// list cannot see a call site added in a new file. Commented-out code must not
// count as a call site, and prose that merely names a needle must not inflate
// the count -- in both directions, only code is evidence.
static bool censusSrcCode(const char* needle, size_t* totalOut,
                          char hits[][64], size_t maxHits, size_t* nHitsOut) {
    static char files[64][64];
    static char noraw[262144];
    static char bare[262144];
    size_t      nFiles = srcCppFiles(files, sizeof(files) / sizeof(files[0]));
    if (nFiles == 0) return false;

    size_t total = 0, nh = 0;
    for (size_t i = 0; i < nFiles; i++) {
        char rel[80];
        snprintf(rel, sizeof(rel), "src/%s", files[i]);
        size_t flen = 0;
        if (!slurpProjectFile(rel, "", &flen)) return false;
        // Raw strings first: stripComments has no state for them, so a page
        // literal full of `//` and quotes can desynchronise it (see
        // stripRawStrings).
        if (!stripRawStrings(srcBuf, noraw, sizeof(noraw))) return false;
        if (!stripComments(noraw, bare, sizeof(bare))) return false;
        size_t n = 0;
        for (const char* p = strstr(bare, needle); p; p = strstr(p + 1, needle)) n++;
        if (n == 0) continue;
        total += n;
        if (nh < maxHits) snprintf(hits[nh], 64, "%s", files[i]);
        nh++;
    }
    *totalOut = total;
    *nHitsOut = nh;
    return true;
}

// ⛔ The global defeat-blocker for the whole pin set. Cycle 2's review defeated
// five pins WITHOUT deleting a single needle: `|| true` on a return, `&& false`
// on an if, `if (false)` around a call. Statement anchoring (hasStmt) kills the
// brace-less wraps; this kills the rest by denying the tokens themselves any
// place in src/*.cpp, where none of them has a legitimate use. A mutant now has
// to actually remove the code, which every other pin here can see.
void test_no_disabled_code_tokens_in_src(void) {
    static const struct { const char* needle; const char* why; } BAD[] = {
        { "if (false)",  "a call left in place behind a condition that can never "
                         "fire keeps every substring pin green with the behaviour "
                         "gone" },
        { "if(false)",   "same, without the space" },
        { "if (0)",      "same, spelled numerically" },
        { "if(0)",       "same, spelled numerically" },
        { "&& false",    "a guard short-circuited to never fire" },
        { "|| true",     "a guard short-circuited to always pass" },
        { "while (false)", "a loop body that never runs" },
    };
    for (size_t i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) {
        size_t total = 0, nh = 0;
        char   hits[8][64];
        if (!censusSrcCode(BAD[i].needle, &total, hits, 8, &nh)) {
            failf("cannot enumerate src/*.cpp for the disabled-code census");
            return;
        }
        if (total != 0) {
            failf("`%s` appears %zu time(s) in src/*.cpp (first: %s) -- %s",
                  BAD[i].needle, total, nh ? hits[0] : "none", BAD[i].why);
            return;
        }
    }
    printf("      [no if(false)/&&false/||true anywhere in src/*.cpp]\n");
}

// The census must not be readable through a raw string literal. web_server.cpp's
// pages are raw strings full of `//`, quotes and braces, and stripComments has
// no state for them -- so without the pre-pass a needle planted in HTML counts
// as a call site (and, worse, the comment stripper can desynchronise and stop
// seeing real code after it). Regression pin for the pre-pass itself.
void test_the_census_cannot_see_inside_a_raw_string(void) {
    static char out[4096];
    const char* src =
        "void f() {\n"
        "  const char* p = R\"raw(<html>needle_xyzzy // not code \" { )raw\";\n"
        "  int real = 1;\n"
        "}\n";
    if (!stripRawStrings(src, out, sizeof(out))) {
        failf("stripRawStrings could not process a trivial raw string");
        return;
    }
    if (strstr(out, "needle_xyzzy")) {
        failf("stripRawStrings left the raw-string BODY in place -- a needle "
              "planted in a page literal would count as a call site");
        return;
    }
    if (!strstr(out, "int real = 1;")) {
        failf("stripRawStrings ate the code after the raw string -- the census "
              "would then be blind to every call site below a page literal");
        return;
    }
    if (!strstr(out, "R\"raw()raw\"")) {
        failf("stripRawStrings did not leave a well-formed empty raw string "
              "behind, so the comment stripper that runs next can desynchronise");
        return;
    }
    printf("      [raw-string bodies are invisible to the census; code after "
           "them is not]\n");
}

// =============================================================================
// PIN DOCTRINE v2 (cycle 4)
// =============================================================================
// A pin can only see what it READS:
//
//   1. A call ARGUMENT nobody compares can be flipped -- `applyCanParams(false)`
//      -> `(true)` turns a consent-free door into one that ACKs on the car's
//      powertrain bus.
//   2. A function BODY nobody reads can be emptied. Deleting
//      `_meta.listenOnly = true;` from Profiles::task() neutered the ⛔ B-1
//      converge, and every existing pin stayed green.
//
// The answers: census consent arguments by exact call text tree-wide (so a
// flipped argument AND a new call site both fail), and pin the load-bearing
// statements of the body WITH their order.
// =============================================================================

// ⛔ Defeat class 1. Every route that hands the CAN adapter its parameters goes
// through Profiles::applyCanParams, and the bool argument is CONSENT to leave
// listen-only. The census is tree-wide and exact: a fourth call site anywhere in
// src/ fails, and so does any change to an existing site's argument text.
void test_apply_can_params_call_sites_are_exact(void) {
    // Tree-wide count first. The definition itself is one of the occurrences of
    // the bare name, so census the CALL text `applyCanParams(` and subtract the
    // definition line, which is `bool Profiles::applyCanParams(`.
    size_t total = 0, nh = 0, defs = 0;
    char   hits[8][64];
    if (!censusSrcCode("applyCanParams(", &total, hits, 8, &nh) ||
        !censusSrcCode("void Profiles::applyCanParams(", &defs, hits, 8, &nh)) {
        failf("cannot census applyCanParams( across src/*.cpp");
        return;
    }
    if (defs != 1) {
        failf("src/ defines applyCanParams %zu times, want exactly 1 -- a second "
              "definition is a second consent rule", defs);
        return;
    }
    if (total - defs != 2) {
        failf("src/ has %zu applyCanParams() CALL sites, want exactly 2 (setup's "
              "boot apply, activate's apply). "
              "⛔ Every door that pushes a profile at the CAN adapter must route "
              "through the choke point with EXPLICIT consent -- a new call site "
              "is a new door, and this census is the only thing that sees it",
              total - defs);
        return;
    }

    // ...and each site by exact statement in its exact body.
    struct Site {
        const char* file;
        const char* marker;
        const char* sig;
        const char* stmt;
        const char* why;
    };
    static const Site SITES[] = {
        { "src/main.cpp", "void setup(", "void setup(",
          "if (profiles.fileLoaded()) profiles.applyCanParams(false);",
          "boot must apply the FILE's parameters without consenting to leave "
          "listen-only -- the clamp is what keeps a rolled-back firmware off the "
          "powertrain bus" },
        { "src/profiles.cpp", "Profiles::activate(", "bool Profiles::activate(",
          "applyCanParams(allowNormal);",
          "activate's consent comes from its CALLER (an owner clicking in the UI "
          "consents; an automatic re-activation does not), so the argument must "
          "stay the parameter, never a literal" },
    };
    static char body[16384];
    for (size_t i = 0; i < sizeof(SITES) / sizeof(SITES[0]); i++) {
        size_t srcLen = 0;
        if (!slurpProjectFile(SITES[i].file, SITES[i].marker, &srcLen)) {
            failf("cannot read %s whole", SITES[i].file);
            return;
        }
        if (!fnCode(srcBuf, SITES[i].sig, body, sizeof(body))) {
            failf("%s has no `%s` body this pin can read",
                  SITES[i].file, SITES[i].sig);
            return;
        }
        if (!hasStmt(body, SITES[i].stmt)) {
            char got[256] = "(no applyCanParams call in this body)";
            stmtOf(body, "applyCanParams(", got, sizeof(got));
            failf("%s: `%s` no longer contains\n        `%s`\n      as a statement "
                  "(found `%s`)\n      -- %s",
                  SITES[i].file, SITES[i].sig, SITES[i].stmt, got, SITES[i].why);
            return;
        }
    }
    printf("      [2 applyCanParams call sites, each pinned by exact statement]\n");
}

// ⛔ Defeat class 2, and ⛔ B-1 itself. The converge is what rewrites a profile
// file whose listenOnly:false was clamped at load, so a ROLLBACK to older
// firmware -- which has no clamp -- boots a file that says listen-only. Deleting
// one assignment from this body defeated the whole invariant silently.
void test_listen_only_converge_actually_converges(void) {
    size_t srcLen = 0;
    if (!slurpProjectFile("src/profiles.cpp", "listenOnlyConvergeNeeded", &srcLen)) {
        failf("cannot read src/profiles.cpp whole");
        return;
    }
    static char body[16384];

    // The ARMING site: the converge is decided by the pure predicate, not by an
    // inline expression nothing can sweep.
    if (!fnCode(srcBuf, "void Profiles::applyCanParams(", body, sizeof(body))) {
        failf("src/profiles.cpp has no `void Profiles::applyCanParams(` body");
        return;
    }
    {
        static const char* const WANT =
            "listenOnlyConvergeNeeded(_fileLoaded, _skippedOnLoad, _meta.listenOnly, lo)";
        char got[320];
        if (!callText(body, "listenOnlyConvergeNeeded(", got, sizeof(got))) {
            failf("applyCanParams no longer calls listenOnlyConvergeNeeded -- the "
                  "⛔ B-1 converge is back to an inline condition nothing proves");
            return;
        }
        if (strcmp(got, WANT) != 0) {
            failf("applyCanParams arms the converge with\n        `%s`\n      want\n"
                  "        `%s`\n      -- the arguments ARE the decision: a "
                  "partially-parsed file (_skippedOnLoad) must never be rewritten, "
                  "and the value compared must be the FILE's, not the live one",
                  got, WANT);
            return;
        }
    }

    // The PERFORMING body. Three load-bearing statements and two order
    // relations: set the file's value, save, and restore it if the save failed.
    if (!fnCode(srcBuf, "void Profiles::task(", body, sizeof(body))) {
        failf("src/profiles.cpp has no `void Profiles::task(` body this pin can "
              "read -- ⛔ B-1's converge lives there and NOTHING read it until "
              "cycle 4, which is how deleting a statement from it kept 154/154");
        return;
    }
    struct Want { const char* stmt; const char* why; };
    static const Want WANT[] = {
        { "_meta.listenOnly = true;",
          "the converge never actually SETS the value it converges -- it saves "
          "the file unchanged, so a rollback still boots listenOnly:false and the "
          "old firmware ACKs on the car's powertrain bus. ⛔ B-1. (This exact "
          "statement was deleted in the cycle-3 review with all 154 tests green)" },
        { "if (saveActive()) {",
          "the converged value is never written to the file, so it dies with the "
          "next reboot and the rollback hazard comes straight back" },
        { "_meta.listenOnly = false;",
          "a FAILED save leaves the in-RAM meta claiming listen-only while the "
          "adapter is in normal mode -- /status then lies, and the next save "
          "persists a value the owner never chose" },
    };
    for (size_t i = 0; i < sizeof(WANT) / sizeof(WANT[0]); i++) {
        if (!hasStmt(body, WANT[i].stmt)) {
            failf("Profiles::task() no longer contains `%s` as a statement -- %s",
                  WANT[i].stmt, WANT[i].why);
            return;
        }
    }
    {
        const char* set     = strstr(body, "_meta.listenOnly = true;");
        const char* save    = strstr(body, "if (saveActive()) {");
        const char* restore = strstr(body, "_meta.listenOnly = false;");
        if (!(set < save && save < restore)) {
            failf("Profiles::task()'s converge is out of order (set@%td save@%td "
                  "restore@%td) -- it must SET the file's value, THEN save, THEN "
                  "restore on failure. Saving first writes the unconverged value; "
                  "restoring before the save throws the converge away",
                  set - body, save - body, restore - body);
            return;
        }
    }
    printf("      [B-1 converge: arm call + 3 body statements + order pinned]\n");
}

// -----------------------------------------------------------------------------
// =============================================================================
// steerZero: optional additive profile key (absent = default binding = on)
// =============================================================================
// serialize -> parse -> serialize must be a fixed point; returns the meta parsed.
static ProfileMeta szRoundTrip(const ProfileMeta& in, char* buf, size_t cap) {
    size_t n = serializeProfile(in, SEED, SEED_N, buf, cap);
    TEST_ASSERT_TRUE(n > 0 && n < cap);
    ProfileMeta m;
    ChannelDef  got[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(buf, n, m, got, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)SEED_N, (uint32_t)r.nChannels);
    static char again[sizeof(GOOD)];
    TEST_ASSERT_EQUAL_UINT32((uint32_t)n, (uint32_t)serializeProfile(m, got, r.nChannels, again, sizeof(again)));
    TEST_ASSERT_EQUAL_STRING(buf, again);
    return m;
}

void test_steer_zero_default_writes_nothing(void) {
    buildSeedJson();
    // the default is the pre-steerZero format, byte for byte
    TEST_ASSERT_NULL(strstr(GOOD, "steerZero"));
    TEST_ASSERT_EQUAL_STRING_LEN("{\"name\":\"mazda_nd2\",\"canBitrate\":500,\"listenOnly\":true,\n\"channels\":[\n",
                                 GOOD, 60);
    static char buf[sizeof(GOOD)];
    ProfileMeta m = szRoundTrip(nd2SeedMeta(), buf, sizeof(buf));
    TEST_ASSERT_FALSE(m.steerZero.off);
    TEST_ASSERT_EQUAL_UINT8(0, (uint8_t)m.steerZero.steer[0]);

    // an object spelling out the DEFAULT names normalizes away on save
    ProfileMeta d = nd2SeedMeta();
    strcpy(d.steerZero.steer, "Steering");
    strcpy(d.steerZero.left,  "WheelFL");
    strcpy(d.steerZero.right, "WheelFR");
    TEST_ASSERT_EQUAL_UINT32((uint32_t)GOOD_LEN, (uint32_t)serializeProfile(d, SEED, SEED_N, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_STRING(GOOD, buf);
}

void test_steer_zero_false_round_trip(void) {
    buildSeedJson();
    ProfileMeta off = nd2SeedMeta();
    off.steerZero.off = true;
    static char buf[sizeof(GOOD)];
    ProfileMeta m = szRoundTrip(off, buf, sizeof(buf));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"listenOnly\":true,\"steerZero\":false,\n\"channels\""));
    TEST_ASSERT_TRUE(m.steerZero.off);
}

void test_steer_zero_custom_names_round_trip(void) {
    buildSeedJson();
    ProfileMeta c = nd2SeedMeta();
    strcpy(c.steerZero.steer, "Steer");
    strcpy(c.steerZero.left,  "FL");
    strcpy(c.steerZero.right, "FR");
    static char buf[sizeof(GOOD)];
    ProfileMeta m = szRoundTrip(c, buf, sizeof(buf));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"steerZero\":{\"steer\":\"Steer\",\"left\":\"FL\",\"right\":\"FR\"},"));
    TEST_ASSERT_FALSE(m.steerZero.off);
    TEST_ASSERT_EQUAL_STRING("Steer", m.steerZero.steer);
    TEST_ASSERT_EQUAL_STRING("FL",    m.steerZero.left);
    TEST_ASSERT_EQUAL_STRING("FR",    m.steerZero.right);
}

void test_steer_zero_malformed_is_default(void) {
    static const char* const BAD[] = {
        "{\"steerZero\":\"Steering\",\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
        "{\"steerZero\":{\"steer\":\"Steering\",\"left\":\"WheelFL\"},\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
        "{\"steerZero\":{\"steer\":1,\"left\":\"a\",\"right\":\"b\"},\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
        "{\"steerZero\":null,\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
        "{\"steerZero\":0,\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
        "{\"steerZero\":true,\"channels\":[{\"sourceId\":134,\"bitLength\":16}]}",
    };
    for (size_t i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) {
        ProfileMeta m;
        ChannelDef  got[4];
        ProfileParseResult r = parseProfile(BAD[i], strlen(BAD[i]), m, got, 4);
        TEST_ASSERT_TRUE(r.ok);
        TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)r.nChannels);
        TEST_ASSERT_FALSE(m.steerZero.off);
        TEST_ASSERT_EQUAL_UINT8(0, (uint8_t)m.steerZero.steer[0]);
    }
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();

    RUN_TEST(test_round_trip_seed_fields_exact);
    RUN_TEST(test_round_trip_decode_equivalence);
    RUN_TEST(test_round_trip_is_a_fixed_point);
    RUN_TEST(test_round_trip_decode_invariant_fuzz);

    RUN_TEST(test_float_writer_text_is_lossless);
    RUN_TEST(test_float_round_trip_named_values);
    RUN_TEST(test_float_extreme_magnitude_boundary);

    RUN_TEST(test_serialize_bounds_and_truncation);
    RUN_TEST(test_serialize_degenerate_arguments);

    RUN_TEST(test_outpid_assignment_and_stability);
    RUN_TEST(test_channel_defaults_minimal);
    RUN_TEST(test_meta_defaults_and_tolerance);

    RUN_TEST(test_garbage_battery);
    RUN_TEST(test_deep_nesting_is_rejected);
    RUN_TEST(test_numeric_string_ids);
    RUN_TEST(test_bool_tolerance);
    RUN_TEST(test_string_truncation_and_escaping);
    RUN_TEST(test_capacity_and_skip_counters);

    RUN_TEST(test_truncation_fuzz);
    RUN_TEST(test_byte_flip_fuzz);

    RUN_TEST(test_sanitize_profile_name);
    RUN_TEST(test_seed_table_and_meta);

    // I3 stage-4 cycle 2: findings B1 (save consent) + N8 (name length)
    RUN_TEST(test_profile_name_fits);
    RUN_TEST(test_profile_save_needs_consent_truth_table);
    // I3 stage-3 cycle 2 (hostile QA): the same two fixes, as properties
    RUN_TEST(test_name_charset_shared_whole_domain);
    RUN_TEST(test_profile_name_fits_length_domain);
    RUN_TEST(test_scratch_path_budget);
    RUN_TEST(test_consent_matches_real_parse_outcomes);
    RUN_TEST(test_consent_join_sees_held_scratch);

    // I3
    RUN_TEST(test_clamp_round_trip_exact);

    // I3 stage 3: hostile QA pass
    RUN_TEST(test_empty_vs_all_rejected_discriminator);
    RUN_TEST(test_full_table_within_json_budget);
    RUN_TEST(test_crud_then_save_load_identical);

    // I3 stage 3, cycle 3: the held-scratch fix delta
    RUN_TEST(test_scratch_held_legacy_is_scoped);
    RUN_TEST(test_boot_rescue_keeps_the_last_copy);
    RUN_TEST(test_held_scratch_callers_answer_honestly);
    RUN_TEST(test_held_recovery_advice_names_a_working_door);
    RUN_TEST(test_export_name_decisions_use_the_sanitized_name);

    // I3 stage 3, cycle 8: the boolean form args
    RUN_TEST(test_channel_bool_args_never_invert);
    RUN_TEST(test_bool_arg_helper_is_wired_in_the_handler);

    // I3 stage-4 cycle-2 findings: F1 (listen-only/bitrate parses, pinned in
    // 10o above), G1 (legacy scratch) and F7 (clamp ordering)
    RUN_TEST(test_legacy_scratch_plan_truth_table);
    RUN_TEST(test_begin_routes_legacy_scratch_through_the_plan);
    RUN_TEST(test_backwards_clamp_is_no_clamp);

    // Stage-3 mutation findings on that delta: parseU32Arg -- the numeric half
    // of F1 and now the gate behind six 400-doors -- had no semantic or source
    // coverage at all (three mutants inside it left the suite green).
    RUN_TEST(test_u32_arg_never_reads_garbage_as_zero);
    RUN_TEST(test_bitrate_door_refuses_garbage);
    RUN_TEST(test_u32_arg_helper_is_wired_in_the_handler);
    RUN_TEST(test_new_api_doors_stay_wired);

    // Stage-4 cycle-3 findings: F-A (the listen-only choke point, replacing
    // door-by-door gating) and F-B (the _fileLoaded clear that ran before a
    // write that can fail). F-C/F-D/F-E/F-F/F-G ride along in the pins above.
    RUN_TEST(test_effective_listen_only_truth_table);
    RUN_TEST(test_listen_only_converge_truth_table);
    RUN_TEST(test_profiles_routes_through_the_clamp_and_gates_the_clear);
    RUN_TEST(test_boot_applies_profile_params_through_the_clamp);
    RUN_TEST(test_the_clamped_value_is_what_reaches_the_driver);
    RUN_TEST(test_force_consent_spellings_are_exact);

    // Source pins: the disabled-code census, and the listen-only converge
    // with its consent call sites.
    RUN_TEST(test_no_disabled_code_tokens_in_src);
    RUN_TEST(test_the_census_cannot_see_inside_a_raw_string);
    RUN_TEST(test_apply_can_params_call_sites_are_exact);
    RUN_TEST(test_listen_only_converge_actually_converges);

    RUN_TEST(test_steer_zero_default_writes_nothing);
    RUN_TEST(test_steer_zero_false_round_trip);
    RUN_TEST(test_steer_zero_custom_names_round_trip);
    RUN_TEST(test_steer_zero_malformed_is_default);

    return UNITY_END();
}
