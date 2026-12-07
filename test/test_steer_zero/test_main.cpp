#include <unity.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "steer_zero.h"
#include "channel_engine.h"
#include "profile_seed.h"
#include "profile_codec.h"

// =============================================================================
// Steering auto-zero: estimator rules + engine wiring
// =============================================================================

void setUp(void) {}
void tearDown(void) {}

static uint32_t rng = 12345;
static float noise(float amp) {            // uniform in [-amp, amp]
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return amp * (2.0f * (float)(rng % 10001) / 10000.0f - 1.0f);
}

// 100 Hz: wheels then steering every 10 ms. Returns the end time.
static uint32_t drive(SteerZero& z, uint32_t t, uint32_t durMs,
                      float steer, float fl, float fr, float steerNoise = 0.0f) {
    for (uint32_t end = t + durMs; t < end; t += 10) {
        z.onLeft(t, fl);
        z.onRight(t, fr);
        z.onSteer(t, steer + noise(steerNoise));
    }
    return t;
}

void test_qualifies_straight(void) {
    SteerZero z;
    uint32_t t = drive(z, 1000, 1500, 5.0f, 20.0f, 20.0f);
    TEST_ASSERT_TRUE(z.qualifies(t - 10));
    TEST_ASSERT_TRUE(z.qualifiedMs() > 0);
}

void test_rejects_slow(void) {
    SteerZero z;
    drive(z, 1000, 6000, 5.0f, 9.9f, 9.9f);
    TEST_ASSERT_EQUAL_UINT32(0, z.qualifiedMs());
    TEST_ASSERT_FALSE(z.learned());
}

void test_rejects_speed_diff(void) {
    SteerZero z;
    drive(z, 1000, 6000, 5.0f, 20.0f, 20.0f * 1.004f);      // 0.4 % > 0.3 %
    TEST_ASSERT_EQUAL_UINT32(0, z.qualifiedMs());

    SteerZero ok;                                            // 0.2 % passes
    drive(ok, 1000, 6000, 5.0f, 20.0f, 20.0f * 1.002f);
    TEST_ASSERT_TRUE(ok.learned());
}

void test_rejects_moving_steering(void) {
    SteerZero z;
    uint32_t t = 1000;
    for (int i = 0; i < 600; i++, t += 10) {                 // 3 deg/s ramp
        z.onLeft(t, 20.0f);
        z.onRight(t, 20.0f);
        z.onSteer(t, 3.0f * (float)i / 100.0f);
    }
    TEST_ASSERT_EQUAL_UINT32(0, z.qualifiedMs());
}

void test_rejects_stale_inputs(void) {
    SteerZero z;
    uint32_t t = drive(z, 1000, 1500, 5.0f, 20.0f, 20.0f);
    uint32_t q = z.qualifiedMs();
    TEST_ASSERT_TRUE(q > 0);
    // wheels stop updating: steering alone must not keep qualifying
    for (uint32_t end = t + 1000; t < end; t += 10) z.onSteer(t, 5.0f);
    TEST_ASSERT_TRUE(z.qualifiedMs() <= q + 200);
    TEST_ASSERT_FALSE(z.qualifies(t));
    // fresh wheels but stale steering
    z.onLeft(t + 300, 20.0f);
    z.onRight(t + 300, 20.0f);
    TEST_ASSERT_FALSE(z.qualifies(t + 300));
}

void test_learns_offset_with_noise(void) {
    SteerZero z;
    drive(z, 1000, 8000, 15.0f, 25.0f, 25.0f, 0.5f);
    TEST_ASSERT_TRUE(z.learned());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, z.offsetDeg());
}

void test_not_learned_before_3s(void) {
    SteerZero z;
    // 1 s to become steady, then qualifying time accrues
    uint32_t t = drive(z, 1000, 3900, 15.0f, 20.0f, 20.0f);
    TEST_ASSERT_FALSE(z.learned());
    TEST_ASSERT_TRUE(z.qualifiedMs() < SteerZero::LEARN_MS);
    drive(z, t, 200, 15.0f, 20.0f, 20.0f);
    TEST_ASSERT_TRUE(z.learned());
}

void test_reset_on_steering_silence(void) {
    SteerZero z;
    uint32_t t = drive(z, 1000, 6000, 15.0f, 20.0f, 20.0f);
    TEST_ASSERT_TRUE(z.learned());
    z.poll(t + 1900);
    TEST_ASSERT_TRUE(z.learned());                          // 1.9 s: still kept
    z.poll(t + 2100);
    TEST_ASSERT_FALSE(z.learned());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, z.offsetDeg());

    // same via a late steering frame (no poll in between)
    SteerZero y;
    t = drive(y, 1000, 6000, 15.0f, 20.0f, 20.0f);
    y.onSteer(t + 2500, -40.0f);
    TEST_ASSERT_FALSE(y.learned());
    TEST_ASSERT_EQUAL_UINT32(0, y.qualifiedMs());
}

void test_slow_refine_after_learned(void) {
    SteerZero z;
    uint32_t t = drive(z, 1000, 6000, 15.0f, 20.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.0f, z.offsetDeg());
    drive(z, t, 2000, 16.0f, 20.0f, 20.0f);                  // a 1 deg shift
    TEST_ASSERT_TRUE(z.offsetDeg() > 15.05f);                // it moves...
    TEST_ASSERT_TRUE(z.offsetDeg() < 15.9f);                 // ...slowly
}

// -----------------------------------------------------------------------------
// Engine wiring: seeded ND2 table, 0x215 wheels + 0x086 steering
// -----------------------------------------------------------------------------
enum { IX_STEERING = 3 };

static void wheelFrame(uint8_t d[8], float fl, float fr) {
    memset(d, 0, 8);
    uint16_t a = (uint16_t)lroundf(fl * 360.0f + 10000.0f);
    uint16_t b = (uint16_t)lroundf(fr * 360.0f + 10000.0f);
    d[0] = a >> 8; d[1] = a & 0xFF; d[2] = b >> 8; d[3] = b & 0xFF;
    d[4] = a >> 8; d[5] = a & 0xFF; d[6] = b >> 8; d[7] = b & 0xFF;
}

static void steerFrame(uint8_t d[8], float deg) {
    memset(d, 0, 8);
    uint16_t u = (uint16_t)lroundf(16000.0f - deg * 10.0f);
    d[0] = u >> 8; d[1] = u & 0xFF;
}

static int16_t steerOut(ChannelEngine& e, float deg, uint32_t t) {
    uint8_t d[8];
    steerFrame(d, deg);
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    size_t n = e.process(0x086, d, 8, out, ChannelEngine::MAX_CHANNELS, t);
    for (size_t i = 0; i < n; i++) {
        if (out[i].pid == CHANNEL_PID_BASE + IX_STEERING)
            return (int16_t)((out[i].data[0] << 8) | out[i].data[1]);
    }
    TEST_FAIL_MESSAGE("no steering output");
    return 0;
}

static uint32_t engineDrive(ChannelEngine& e, uint32_t t, uint32_t durMs, float deg) {
    ChannelEngine::Out out[ChannelEngine::MAX_CHANNELS];
    uint8_t d[8];
    for (uint32_t end = t + durMs; t < end; t += 10) {
        wheelFrame(d, 22.0f, 22.0f);
        e.process(0x215, d, 8, out, ChannelEngine::MAX_CHANNELS, t);
        steerOut(e, deg, t);
    }
    return t;
}

void test_engine_corrects_after_learned(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    e.setSteerZero(nd2SeedMeta().steerZero);
    TEST_ASSERT_TRUE(e.steerZeroEnabled());

    // before learned: identical to the plain engine
    ChannelEngine plain;
    plain.seedMazdaNd2();
    TEST_ASSERT_EQUAL_INT16(steerOut(plain, 15.0f, 0), steerOut(e, 15.0f, 1000));

    uint32_t t = engineDrive(e, 1000, 6000, 15.0f);
    TEST_ASSERT_TRUE(e.steerZero.learned());
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 15.0f, e.steerZero.offsetDeg());

    TEST_ASSERT_INT_WITHIN(1, 0,    steerOut(e, 15.0f,  t));   // straight -> 0
    TEST_ASSERT_INT_WITHIN(1, 1000, steerOut(e, 115.0f, t));   // +100.0 deg
    // the clamp still applies AFTER the correction
    TEST_ASSERT_EQUAL_INT16(6000,  steerOut(e, 700.0f, t));    // 685 -> 600
    TEST_ASSERT_EQUAL_INT16(-6000, steerOut(e, -590.0f, t));   // -605 -> -600

    // live preview shows the corrected value
    int64_t raw; float phys;
    TEST_ASSERT_TRUE(e.lastValue(IX_STEERING, raw, phys));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -600.0f, phys);
}

void test_engine_off_when_opted_out(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    TEST_ASSERT_TRUE(e.steerZeroEnabled());              // zeroed cfg = default = on
    SteerZeroConfig off;
    memset(&off, 0, sizeof(off));
    off.off = true;
    e.setSteerZero(off);
    TEST_ASSERT_FALSE(e.steerZeroEnabled());
    uint32_t t = engineDrive(e, 1000, 6000, 15.0f);
    TEST_ASSERT_FALSE(e.steerZero.learned());
    TEST_ASSERT_EQUAL_INT16(150, steerOut(e, 15.0f, t));
}

void test_engine_binding_follows_table(void) {
    ChannelEngine e;
    e.seedMazdaNd2();
    e.setSteerZero(nd2SeedMeta().steerZero);
    engineDrive(e, 1000, 6000, 15.0f);
    TEST_ASSERT_TRUE(e.steerZero.learned());
    // removing an unrelated channel BEFORE the inputs shifts their indices:
    // the binding follows by name, and a moved binding relearns
    TEST_ASSERT_TRUE(e.removeChannel(0));
    TEST_ASSERT_TRUE(e.steerZeroEnabled());
    TEST_ASSERT_FALSE(e.steerZero.learned());
    // removing a bound input disables it
    int fl = -1;
    for (size_t i = 0; i < e.channelCount(); i++)
        if (strcmp(e.channel(i)->name, "WheelFL") == 0) fl = (int)i;
    TEST_ASSERT_TRUE(fl >= 0);
    TEST_ASSERT_TRUE(e.removeChannel((size_t)fl));
    TEST_ASSERT_FALSE(e.steerZeroEnabled());
}

// Load a profile document into an engine exactly as profiles.cpp does.
static bool loadDoc(ChannelEngine& e, const char* json) {
    ProfileMeta m;
    ChannelDef  defs[ChannelEngine::MAX_CHANNELS];
    ProfileParseResult r = parseProfile(json, strlen(json), m, defs, ChannelEngine::MAX_CHANNELS);
    TEST_ASSERT_TRUE(r.ok);
    e.clear();
    for (size_t i = 0; i < r.nChannels; i++) e.addChannel(defs[i]);
    e.setSteerZero(m.steerZero);
    return e.steerZeroEnabled();
}

#define CH3(a, b, c) "\"channels\":[{\"name\":\"" a "\",\"sourceId\":134,\"bitLength\":16}," \
    "{\"name\":\"" b "\",\"sourceId\":533,\"bitLength\":16}," \
    "{\"name\":\"" c "\",\"sourceId\":533,\"startBit\":16,\"bitLength\":16}]"

void test_profile_key_semantics(void) {
    ChannelEngine e;
    // absent + default names present -> on (the owner's existing mazda_nd2.json)
    TEST_ASSERT_TRUE(loadDoc(e, "{" CH3("Steering", "WheelFL", "WheelFR") "}"));
    // absent + names missing -> off
    TEST_ASSERT_FALSE(loadDoc(e, "{" CH3("Steering", "WheelFL", "FR") "}"));
    TEST_ASSERT_FALSE(loadDoc(e, "{\"channels\":[]}"));
    // explicit opt-out
    TEST_ASSERT_FALSE(loadDoc(e, "{\"steerZero\":false," CH3("Steering", "WheelFL", "WheelFR") "}"));
    // true / malformed = absent
    TEST_ASSERT_TRUE(loadDoc(e, "{\"steerZero\":true," CH3("Steering", "WheelFL", "WheelFR") "}"));
    TEST_ASSERT_TRUE(loadDoc(e, "{\"steerZero\":\"x\"," CH3("Steering", "WheelFL", "WheelFR") "}"));
    // custom names
    TEST_ASSERT_TRUE(loadDoc(e, "{\"steerZero\":{\"steer\":\"S\",\"left\":\"L\",\"right\":\"R\"},"
                                CH3("S", "L", "R") "}"));
    TEST_ASSERT_FALSE(loadDoc(e, "{\"steerZero\":{\"steer\":\"S\",\"left\":\"L\",\"right\":\"R\"},"
                                 CH3("Steering", "WheelFL", "WheelFR") "}"));
}

int main(int argc, char** argv) {
    (void)argc; (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_qualifies_straight);
    RUN_TEST(test_rejects_slow);
    RUN_TEST(test_rejects_speed_diff);
    RUN_TEST(test_rejects_moving_steering);
    RUN_TEST(test_rejects_stale_inputs);
    RUN_TEST(test_learns_offset_with_noise);
    RUN_TEST(test_not_learned_before_3s);
    RUN_TEST(test_reset_on_steering_silence);
    RUN_TEST(test_slow_refine_after_learned);
    RUN_TEST(test_engine_corrects_after_learned);
    RUN_TEST(test_engine_off_when_opted_out);
    RUN_TEST(test_profile_key_semantics);
    RUN_TEST(test_engine_binding_follows_table);
    return UNITY_END();
}
