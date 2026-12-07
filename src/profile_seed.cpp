#include "profile_seed.h"
#include <string.h>

// =============================================================================
// Verified mazda_nd2 seed (docs/nd2-can-channels.md, ported 1:1)
// =============================================================================
// The RC-form equation and its linear (scale/offset) form are noted per row.
// Constants are written as C expressions, not decimal approximations, so the
// binary-exact ones stay exact (1/2.56 = 0.390625, 156/2.56 = 60.9375).
// Temperatures get 2-byte signed output: -40 C is valid, u8 would wrap and s8
// would top out at 127 C.
// outPid is assigned CHANNEL_PID_BASE + index by nd2SeedChannel().
//
// These values are the ones the native fixture tests assert against -- change a
// number here only with a doc update and a fixture update to match.
// =============================================================================
static const ChannelDef ND2_SEED[] = {
    // name        enabled  id     sBit len  BE     signed  scale             offset              clampLo clampHi  outMul  oB oSigned  pid  unit
    // bytesToUInt(raw,0,2)/4
    { "RPM",       true,  0x202,   0, 16, true,  false,  0.25f,            0.0f,               0.0f,   0.0f,    1.0f,   2, false,   0, "rpm" },
    // E/2.5  (byte 4)
    { "Throttle",  true,  0x202,  32,  8, true,  false,  0.4f,             0.0f,               0.0f,   0.0f,    1.0f,   1, false,   0, "%"   },
    // bytesToInt(raw,2,2)/360  -> m/s, RC divides by 100
    { "Speed",     true,  0x202,  16, 16, true,  true,   1.0f/360,         0.0f,               0.0f,   0.0f,    100.0f, 2, true,    0, "m/s" },
    // (16000 - bytesToUInt(raw,0,2))*0.1  -> 0.1 deg resolution, RC divides by 10
    // Clamped to +/-600 deg: the ND2 wheel travels ~+/-540, and raw values past
    // 22000 (physically unreachable) would otherwise drive the s16 output into
    // saturation, showing RaceChrono a hard -3276.8 deg instead of a sane rail.
    { "Steering",  true,  0x086,   0, 16, true,  false,  -0.1f,            1600.0f,            -600.0f, 600.0f, 10.0f,  2, true,    0, "deg" },
    // min(max(bitsToUInt(raw,28,12)-154,0)/4,100)  -- /4 is monotonic, so
    // clamping the physical value is equivalent to RC's min/max nesting
    { "Brake",     true,  0x078,  28, 12, true,  false,  0.25f,            -38.5f,             0.0f,   100.0f,  1.0f,   1, false,   0, "%"   },
    // legacy community scaling of the same field: (x-156)/2.56, kept for
    // comparability with sessions recorded before the rescale
    { "BrakePos",  true,  0x078,  28, 12, true,  false,  1.0f/2.56f,       -156.0f/2.56f,      0.0f,   100.0f,  1.0f,   1, false,   0, "%"   },
    // A - 40  (byte 0)
    { "Coolant",   true,  0x420,   0,  8, true,  false,  1.0f,             -40.0f,             0.0f,   0.0f,    1.0f,   2, true,    0, "C"   },
    // bytesToUInt(raw,4,1) - 40
    { "IAT",       true,  0x4FA,  32,  8, true,  false,  1.0f,             -40.0f,             0.0f,   0.0f,    1.0f,   2, true,    0, "C"   },
    // (bytesToUInt(raw,b,2)-10000)/360, b = 0/2/4/6
    { "WheelFL",   true,  0x215,   0, 16, true,  false,  1.0f/360,         -10000.0f/360,      0.0f,   0.0f,    100.0f, 2, true,    0, "m/s" },
    { "WheelFR",   true,  0x215,  16, 16, true,  false,  1.0f/360,         -10000.0f/360,      0.0f,   0.0f,    100.0f, 2, true,    0, "m/s" },
    { "WheelRL",   true,  0x215,  32, 16, true,  false,  1.0f/360,         -10000.0f/360,      0.0f,   0.0f,    100.0f, 2, true,    0, "m/s" },
    { "WheelRR",   true,  0x215,  48, 16, true,  false,  1.0f/360,         -10000.0f/360,      0.0f,   0.0f,    100.0f, 2, true,    0, "m/s" },
};
static const size_t ND2_SEED_COUNT = sizeof(ND2_SEED) / sizeof(ND2_SEED[0]);

size_t nd2SeedCount() {
    return ND2_SEED_COUNT;
}

ChannelDef nd2SeedChannel(size_t i) {
    ChannelDef d;
    memset(&d, 0, sizeof(d));
    if (i >= ND2_SEED_COUNT) return d;      // zeroed => validDef rejects it
    d = ND2_SEED[i];
    d.outPid = CHANNEL_PID_BASE + (uint32_t)i;
    return d;
}

int nd2SeedIndexForName(const char* name) {
    if (!name || name[0] == '\0') return -1;
    for (size_t i = 0; i < ND2_SEED_COUNT; i++) {
        if (strcmp(ND2_SEED[i].name, name) == 0) return (int)i;
    }
    return -1;
}

ProfileMeta nd2SeedMeta() {
    ProfileMeta m;
    memset(&m, 0, sizeof(m));
    size_t i = 0;
    for (const char* s = PROFILE_DEFAULT_NAME; *s && i + 1 < sizeof(m.name); s++) {
        m.name[i++] = *s;
    }
    m.name[i]         = '\0';
    m.canBitrateKbps  = 500;
    m.listenOnly      = true;               // safety default at every layer
    // steerZero stays zeroed: the default binding (Steering/WheelFL/WheelFR) is on
    return m;
}
