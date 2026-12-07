#include "channel_engine.h"
#include "profile_seed.h"   // the mazda_nd2 table lives there now
#include <string.h>
#include <math.h>
#include <float.h>

ChannelEngine channelEngine;

// -----------------------------------------------------------------------------
// Definition validity
// -----------------------------------------------------------------------------
// Range-compare rather than isfinite(): no macro/namespace portability
// questions between the host and xtensa toolchains, and nothing an optimizer
// can fold away. NaN fails the self-compare, +/-Inf fail the bounds.
static bool finiteF(float v) {
    return v == v && v >= -FLT_MAX && v <= FLT_MAX;
}

bool ChannelEngine::validDef(const ChannelDef& d) {
    if (d.bitLength < 1 || d.bitLength > 32) return false;
    if ((uint16_t)d.startBit + d.bitLength > 64) return false;
    if (d.outBytes < 1 || d.outBytes > 4) return false;
    // Little-endian only makes sense byte-aligned; a straddling LE bit field
    // has no agreed meaning, so reject rather than guess.
    if (!d.bigEndian && ((d.startBit & 7) || (d.bitLength & 7))) return false;
    // Hand-edited profile JSON can carry NaN/Inf. The math downstream is
    // defensive about it, but a channel whose formula is not a number is
    // meaningless -- reject it at the door instead of emitting 0 forever.
    if (!finiteF(d.scale) || !finiteF(d.offset) || !finiteF(d.outMul)) return false;
    if (!finiteF(d.clampLo) || !finiteF(d.clampHi)) return false;
    return true;
}

// -----------------------------------------------------------------------------
// Channel table
// -----------------------------------------------------------------------------
void ChannelEngine::clear() {
    n = 0;
    memset(hasVal, 0, sizeof(hasVal));
    memset(lastRaw, 0, sizeof(lastRaw));
    memset(lastPhys, 0, sizeof(lastPhys));
    szResolve();
}

// The reserved synthetic window: base .. base+255 (freePid only ever hands out
// ids from it, so 256 slots covers MAX_CHANNELS eight times over).
bool ChannelEngine::pidInRange(uint32_t pid) {
    return pid >= CHANNEL_PID_BASE && pid <= CHANNEL_PID_BASE + 255;
}

bool ChannelEngine::pidTaken(uint32_t pid) const {
    for (size_t i = 0; i < n; i++) {
        if (defs[i].outPid == pid) return true;
    }
    return false;
}

uint32_t ChannelEngine::freePid() const {
    for (uint32_t k = 0; k < 256; k++) {
        uint32_t pid = CHANNEL_PID_BASE + k;
        if (!pidTaken(pid)) return pid;
    }
    return 0;   // unreachable with MAX_CHANNELS = 32
}

bool ChannelEngine::addChannel(const ChannelDef& d) {
    if (n >= MAX_CHANNELS) return false;
    if (!validDef(d)) return false;

    defs[n] = d;
    defs[n].name[sizeof(defs[n].name) - 1] = '\0';
    defs[n].unit[sizeof(defs[n].unit) - 1] = '\0';

    // Two channels sharing a synthetic id would emit contradictory frames under
    // the same RaceChrono channel, and a synthetic id OUTSIDE the reserved
    // range would collide with the raw forward of a real bus id. Re-home the
    // newcomer onto the lowest free base+k instead of dropping it: the caller's
    // data survives, and the table invariant "outPid is unique and in range"
    // holds no matter who calls us (profile load, /api/channels CRUD). Existing
    // channels are never renumbered -- an owner's RaceChrono mapping must not
    // shift under a live edit.
    if (!pidInRange(d.outPid) || pidTaken(d.outPid)) {
        uint32_t pid = freePid();
        if (pid == 0) return false;
        defs[n].outPid = pid;
    }

    lastRaw[n]  = 0;
    lastPhys[n] = 0.0f;
    hasVal[n]   = false;
    n++;
    szResolve();
    return true;
}

// In-place edit. The synthetic id is machine identity, so it is carried over
// from the OLD def and the caller's value is ignored outright: CAMPAIGN
// decision 8 promises that tuning scale/offset/clamp mid-session cannot move
// the RaceChrono channel the owner already mapped to a gauge. An invalid def is
// rejected before anything is written, so a bad edit leaves the channel decoding
// exactly as it did before.
bool ChannelEngine::updateChannel(size_t i, const ChannelDef& d) {
    if (i >= n) return false;
    if (!validDef(d)) return false;

    uint32_t keepPid = defs[i].outPid;
    defs[i] = d;
    defs[i].name[sizeof(defs[i].name) - 1] = '\0';
    defs[i].unit[sizeof(defs[i].unit) - 1] = '\0';
    defs[i].outPid = keepPid;

    // The stored last value was produced by the OLD formula; keeping it would
    // show a stale physical reading next to the new definition in the live
    // preview until the next matching frame arrives.
    lastRaw[i]  = 0;
    lastPhys[i] = 0.0f;
    hasVal[i]   = false;
    // A new formula on an auto-zero input invalidates the learned offset.
    if ((int)i == szS || (int)i == szL || (int)i == szR) steerZero.reset();
    szResolve();
    return true;
}

bool ChannelEngine::removeChannel(size_t i) {
    if (i >= n) return false;

    for (size_t k = i + 1; k < n; k++) {
        defs[k - 1]     = defs[k];
        lastRaw[k - 1]  = lastRaw[k];
        lastPhys[k - 1] = lastPhys[k];
        hasVal[k - 1]   = hasVal[k];
    }
    n--;

    // Wipe the vacated slot so a later addChannel cannot inherit a stale pid
    // through pidTaken() or a stale reading through hasVal.
    memset(&defs[n], 0, sizeof(defs[n]));
    lastRaw[n]  = 0;
    lastPhys[n] = 0.0f;
    hasVal[n]   = false;
    szResolve();
    return true;
}

// -----------------------------------------------------------------------------
// Steering auto-zero binding
// -----------------------------------------------------------------------------
void ChannelEngine::setSteerZero(const SteerZeroConfig& cfg) {
    szCfg = cfg;
    szCfg.steer[sizeof(szCfg.steer) - 1] = '\0';
    szCfg.left[sizeof(szCfg.left) - 1]   = '\0';
    szCfg.right[sizeof(szCfg.right) - 1] = '\0';
    steerZero.reset();
    szResolve();
}

static int indexOfName(const ChannelDef* defs, size_t n, const char* name) {
    if (!name || !name[0]) return -1;
    for (size_t i = 0; i < n; i++) {
        if (strcmp(defs[i].name, name) == 0) return (int)i;
    }
    return -1;
}

// Indices shift on remove and names change on update, so the binding is
// re-derived after every table edit. A binding that MOVES forgets the offset.
void ChannelEngine::szResolve() {
    bool dflt = !szCfg.steer[0];
    int s = szCfg.off ? -1 : indexOfName(defs, n, dflt ? STEER_ZERO_DEF_STEER : szCfg.steer);
    int l = szCfg.off ? -1 : indexOfName(defs, n, dflt ? STEER_ZERO_DEF_LEFT  : szCfg.left);
    int r = szCfg.off ? -1 : indexOfName(defs, n, dflt ? STEER_ZERO_DEF_RIGHT : szCfg.right);
    if (s != szS || l != szL || r != szR) steerZero.reset();
    szS = s; szL = l; szR = r;
}

void ChannelEngine::seedMazdaNd2() {
    clear();
    for (size_t i = 0; i < nd2SeedCount(); i++) {
        addChannel(nd2SeedChannel(i));
    }
}

// -----------------------------------------------------------------------------
// Extraction — mirrors RaceChrono bitsToUInt / bytesToUInt / bytesToInt
// -----------------------------------------------------------------------------
bool ChannelEngine::extractRaw(const uint8_t* data, uint8_t dlc,
                               const ChannelDef& d, int64_t& raw) {
    if (!data || !validDef(d)) return false;
    if (dlc > 8) dlc = 8;

    // Per-frame guard: never read bytes this frame did not carry.
    uint16_t end = (uint16_t)d.startBit + d.bitLength;
    if (end > (uint16_t)dlc * 8) return false;

    uint64_t acc = 0;
    if (d.bigEndian) {
        // MSB-first across the payload: bit 0 = MSB of byte 0
        for (uint16_t i = d.startBit; i < end; i++) {
            acc = (acc << 1) | ((data[i >> 3] >> (7 - (i & 7))) & 1);
        }
    } else {
        // byte-aligned little-endian: combine bytes in reverse order
        uint8_t first = d.startBit >> 3;
        uint8_t count = d.bitLength >> 3;
        for (uint8_t k = count; k > 0; k--) {
            acc = (acc << 8) | data[first + k - 1];
        }
    }

    int64_t v = (int64_t)acc;
    if (d.isSigned && ((acc >> (d.bitLength - 1)) & 1ULL)) {
        v -= (int64_t)1 << d.bitLength;   // sign-extend from bitLength
    }
    raw = v;
    return true;
}

// -----------------------------------------------------------------------------
// Scaling — clamp is applied to the PHYSICAL value, before output scaling
// (brake -0.5 % must clamp to 0, not round to -1)
// -----------------------------------------------------------------------------
static double linearPhysical(const ChannelDef& d, int64_t raw) {
    return (double)raw * (double)d.scale + (double)d.offset;
}

double ChannelEngine::computePhysical(const ChannelDef& d, int64_t raw) {
    return clampPhysical(d, linearPhysical(d, raw));
}

double ChannelEngine::clampPhysical(const ChannelDef& d, double p) {
    // lo<hi clamps; lo>=hi means NO clamp -- tolerated from a hand-edited file
    // (the codec keeps whatever it reads), refused at the API door where a
    // swapped pair would silently drop a safety rail.
    if (d.clampLo < d.clampHi) {
        if (p < (double)d.clampLo)      p = (double)d.clampLo;
        else if (p > (double)d.clampHi) p = (double)d.clampHi;
    }
    return p;
}

// -----------------------------------------------------------------------------
// Output encoding — big-endian, saturating
// -----------------------------------------------------------------------------
// Saturation is mandatory: a wraparound would hand RaceChrono garbage on an
// out-of-range transient. Big-endian matches RC's bytesToInt/bytesToUInt read.
uint8_t ChannelEngine::encodeOut(const ChannelDef& d, double physical, uint8_t out[8]) {
    memset(out, 0, 8);

    uint8_t nb = d.outBytes;
    if (nb < 1) nb = 1;
    if (nb > 4) nb = 4;

    // A hand-edited profile can carry NaN/Inf; llround on those is undefined.
    double p = physical * (double)d.outMul;
    long long v;
    if (!(p == p)) {
        v = 0;                            // NaN -> 0
    } else {
        if (p >  4.0e18) p =  4.0e18;     // keep llround in range (also +/-Inf)
        if (p < -4.0e18) p = -4.0e18;
        v = llround(p);
    }

    long long lo, hi;
    if (d.outSigned) {
        hi =  ((long long)1 << (8 * nb - 1)) - 1;
        lo = -((long long)1 << (8 * nb - 1));
    } else {
        hi = ((long long)1 << (8 * nb)) - 1;
        lo = 0;
    }
    if (v > hi) v = hi;
    if (v < lo) v = lo;

    uint64_t u = (uint64_t)v;
    for (uint8_t i = 0; i < nb; i++) {
        out[i] = (uint8_t)((u >> (8 * (nb - 1 - i))) & 0xFF);
    }
    return nb;
}

// -----------------------------------------------------------------------------
// Hot path: decode one received frame
// -----------------------------------------------------------------------------
size_t ChannelEngine::process(uint32_t id, const uint8_t* data, uint8_t dlc,
                              Out* out, size_t maxOut, uint32_t nowMs) {
    if (!data || !out) return 0;

    size_t k = 0;
    for (size_t i = 0; i < n && k < maxOut; i++) {
        const ChannelDef& d = defs[i];
        if (!d.enabled || d.sourceId != id) continue;

        int64_t raw;
        if (!extractRaw(data, dlc, d, raw)) continue;

        double p;
        if ((int)i == szS && steerZeroEnabled()) {
            // Learn from the RAW angle, subtract before the clamp. Until learned
            // this is exactly computePhysical(): same double math, no offset.
            double u = linearPhysical(d, raw);
            steerZero.onSteer(nowMs, (float)u);
            if (steerZero.learned()) u -= (double)steerZero.offsetDeg();
            p = clampPhysical(d, u);
        } else {
            p = computePhysical(d, raw);
            if (steerZeroEnabled()) {
                if ((int)i == szL)      steerZero.onLeft(nowMs, (float)p);
                else if ((int)i == szR) steerZero.onRight(nowMs, (float)p);
            }
        }
        lastRaw[i]  = raw;                  // full width: a u32 field is not -1
        lastPhys[i] = (float)p;
        hasVal[i]   = true;

        out[k].pid = d.outPid;
        out[k].dlc = encodeOut(d, p, out[k].data);
        k++;
    }
    return k;
}

bool ChannelEngine::lastValue(size_t i, int64_t& raw, float& physical) const {
    if (i >= n || !hasVal[i]) return false;
    raw      = lastRaw[i];
    physical = lastPhys[i];
    return true;
}
