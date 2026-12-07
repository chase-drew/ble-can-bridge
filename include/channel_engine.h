#ifndef CHANNEL_ENGINE_H
#define CHANNEL_ENGINE_H

#include <stdint.h>
#include <stddef.h>
#include "steer_zero.h"

// =============================================================================
// Channel decode engine
// =============================================================================
// Decodes raw CAN frames on-device into pre-scaled integer "synthetic" frames
// RaceChrono can read with no equation at all (at most a /10 or /100 divide
// where sub-unit resolution matters).
//
// Extraction mirrors RaceChrono's own accessors EXACTLY, so every verified
// equation in docs/nd2-can-channels.md ports 1:1:
//   bytesToUInt/bytesToInt(raw, s, n)  ==  startBit s*8, bitLength n*8, big-endian
//   bitsToUInt(raw, startBit, bitLen)  ==  MSB-first bit indexing across the
//                                          payload (bit 0 = MSB of byte 0)
//
// Pure C++ on purpose: no Arduino headers, no heap, no I/O. The decode math
// unit-tests natively on the host, and process() is safe on the CAN hot path.
// =============================================================================

// Synthetic CAN ids are 29-bit extended, well clear of real bus traffic.
// sendFrame() packs the id little-endian, so 29-bit values transmit fine.
static const uint32_t CHANNEL_PID_BASE = 0x1F000000UL;

// One decoded channel: bit-field extraction, linear scaling, integer output.
// Every field is runtime-editable (profiles/UI land in I2/I3).
struct ChannelDef {
    char     name[24];
    bool     enabled;

    // Extraction
    uint32_t sourceId;      // real CAN id to decode from
    uint8_t  startBit;      // RC bit indexing: bit 0 = MSB of byte 0
    uint8_t  bitLength;     // 1..32
    bool     bigEndian;     // true = RC MSB-first; false = byte-aligned LE only
    bool     isSigned;      // two's complement, sign-extended from bitLength

    // physical = raw * scale + offset, clamped into [clampLo, clampHi] iff
    // clampLo < clampHi (equal/inverted means "no clamp")
    float    scale;
    float    offset;
    float    clampLo;
    float    clampHi;

    // Output: tx int = round(physical * outMul), written big-endian in outBytes
    // bytes (matches RaceChrono's bytesToInt/bytesToUInt read of the payload)
    float    outMul;
    uint8_t  outBytes;      // 1..4
    bool     outSigned;
    uint32_t outPid;        // synthetic CAN id, CHANNEL_PID_BASE + index
    char     unit[8];       // "rpm", "%", "C", "m/s", "deg", ...
};

class ChannelEngine {
public:
    static const size_t MAX_CHANNELS = 32;

    // One synthetic frame ready for bleRaceChrono.sendFrame()
    struct Out {
        uint32_t pid;
        uint8_t  dlc;
        uint8_t  data[8];
    };

    void   clear();
    // false if full or invalid. An outPid of 0, one already in the table, or one
    // outside CHANNEL_PID_BASE..CHANNEL_PID_BASE+255 is re-homed onto the lowest
    // free CHANNEL_PID_BASE + k (the channel is kept, never dropped); existing
    // channels are never renumbered. Out-of-range is re-homed rather than
    // honoured because a synthetic frame wearing a real bus id (0x202, say)
    // would collide with the raw forward of that same id inside RaceChrono.
    bool   addChannel(const ChannelDef& d);
    // Replace channel i in place. The existing outPid is ALWAYS preserved --
    // synthetic ids are machine identity, and an owner's RaceChrono mapping must
    // survive a mid-session formula tweak (CAMPAIGN decision 8). An invalid def
    // is rejected and the old one left untouched; on success the channel's
    // last-decoded value is forgotten (it was computed with the old formula).
    bool   updateChannel(size_t i, const ChannelDef& d);
    // Drop channel i; later channels (and their last values) shift down one, so
    // indices are NOT stable across a remove -- callers re-read the table.
    bool   removeChannel(size_t i);
    size_t channelCount() const { return n; }
    const ChannelDef* channel(size_t i) const { return i < n ? &defs[i] : 0; }

    // Load the verified mazda_nd2 defaults (12 channels, from profile_seed).
    // Pure table copy — no I/O, no heap, safe to call from setup(). This is the
    // fallback every profile-load failure path lands on.
    void   seedMazdaNd2();

    // Decode one received frame. Fills up to maxOut entries of out[] and
    // returns how many were emitted. No allocation, no blocking.
    // nowMs (additive, default 0) timestamps the steering auto-zero inputs;
    // pass millis(). Without auto-zero configured it is ignored.
    size_t process(uint32_t id, const uint8_t* data, uint8_t dlc,
                   Out* out, size_t maxOut, uint32_t nowMs = 0);

    // Steering auto-zero (see steer_zero.h). Channels are bound BY NAME and
    // re-resolved on every table change; cfg.off or a missing channel turns it
    // off, an empty cfg.steer means the default names. Once
    // learned, the steering channel transmits clamp(raw-physical - offset);
    // until then it transmits exactly what it always did.
    void setSteerZero(const SteerZeroConfig& cfg);
    bool steerZeroEnabled() const { return szS >= 0 && szL >= 0 && szR >= 0; }
    SteerZero steerZero;

    // Last decode per channel (live preview reads this). False until the
    // channel has decoded at least one frame. raw is the extracted field value,
    // int64 so a full 32-bit UNSIGNED field reads 4294967295 rather than -1.
    bool   lastValue(size_t i, int64_t& raw, float& physical) const;

    // Pipeline stages, static so they unit-test directly.
    static bool    validDef(const ChannelDef& d);
    static bool    extractRaw(const uint8_t* data, uint8_t dlc,
                              const ChannelDef& d, int64_t& raw);
    static double  computePhysical(const ChannelDef& d, int64_t raw);
    static double  clampPhysical(const ChannelDef& d, double p);
    static uint8_t encodeOut(const ChannelDef& d, double physical, uint8_t out[8]);

    // True for an id inside the reserved synthetic window (base .. base+255).
    static bool pidInRange(uint32_t pid);

private:
    bool     pidTaken(uint32_t pid) const;
    uint32_t freePid() const;          // lowest unused base+k, 0 if none
    void     szResolve();              // re-bind steer-zero channel indices

    SteerZeroConfig szCfg = {};
    int        szS = -1, szL = -1, szR = -1;

    ChannelDef defs[MAX_CHANNELS];
    int64_t    lastRaw[MAX_CHANNELS];
    float      lastPhys[MAX_CHANNELS];
    bool       hasVal[MAX_CHANNELS];
    size_t     n = 0;
};

extern ChannelEngine channelEngine;

#endif // CHANNEL_ENGINE_H
