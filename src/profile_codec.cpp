#include "profile_codec.h"
#include <ArduinoJson.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <float.h>

// =============================================================================
// Profile JSON codec -- see profile_codec.h for the schema and its guarantees
// =============================================================================
// Everything here assumes the input is hostile (these files are hand-edited).
// Rules of the house:
//   - absent / JSON null  -> documented default
//   - present but wrong   -> the CHANNEL is skipped, not silently defaulted,
//                            so a typo is visible instead of quietly wrong
//     (exception: bools and outPid stay tolerant -- neither can corrupt a
//      decode formula, and outPid is machine-assigned identity, not owner data)
//   - non-finite float    -> channel skipped (NaN/Inf would poison the math)
// =============================================================================

// Range-compare rather than isfinite(): no macro/namespace portability
// questions between the host and xtensa toolchains, and nothing an optimizer
// can fold away. NaN fails the self-compare, +/-Inf fail the bounds.
static bool finiteD(double v) {
    return v == v && v >= -DBL_MAX && v <= DBL_MAX;
}

// True for any JSON number (integer or float); false for strings/bools/objects.
static bool isNum(JsonVariantConst v) {
    return v.is<double>() || v.is<long long>() || v.is<unsigned long long>();
}

static void copyStr(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    size_t i = 0;
    if (src) {
        for (; src[i] != '\0' && i + 1 < cap; i++) dst[i] = src[i];
    }
    dst[i] = '\0';
}

// Accepts a JSON number or a "0x202"/"514" string (strtoull base 0), so an id
// can be hand-written in the same hex the CAN docs use.
static bool readU32(JsonVariantConst v, uint32_t& o) {
    if (v.isNull()) return false;

    if (v.is<const char*>()) {
        const char* s = v.as<const char*>();
        if (!s) return false;
        while (*s == ' ' || *s == '\t') s++;
        if (*s == '\0') return false;
        char* end = 0;
        unsigned long long x = strtoull(s, &end, 0);
        if (end == s || x > 0xFFFFFFFFULL) return false;
        while (*end == ' ' || *end == '\t') end++;
        if (*end != '\0') return false;              // trailing junk
        o = (uint32_t)x;
        return true;
    }

    if (!isNum(v)) return false;
    double d = v.as<double>();
    if (!finiteD(d) || d < 0.0 || d > 4294967295.0) return false;
    o = (uint32_t)d;
    return true;
}

// Integer field with a range. Always writes `o`. Sets `bad` when the key is
// present-but-unusable, or missing while required.
static void readUInt(JsonVariantConst v, bool required, uint32_t def,
                     uint32_t lo, uint32_t hi, uint32_t& o, bool& bad) {
    o = def;
    if (v.isNull()) {
        if (required) bad = true;
        return;
    }
    uint32_t x = 0;
    if (!readU32(v, x) || x < lo || x > hi) { bad = true; return; }
    o = x;
}

// Round-trip tolerance at the float rail: the writer prints %.9g, and %.9g of
// FLT_MAX is 3.40282347e+38 -- very slightly ABOVE FLT_MAX. Rejecting that would
// mean a channel the firmware itself legally saved gets skipped on the next
// load, which is data loss disguised as strictness. Anything within 1e-7
// relative of the rail is therefore clamped onto it; beyond that is still a
// genuine out-of-range value and still skips the channel.
static const double FLT_MAX_D    = (double)FLT_MAX;
static const double FLT_MAX_SLOP = FLT_MAX_D * 1.0000001;

static void readFloat(JsonVariantConst v, float def, float& o, bool& bad) {
    o = def;
    if (v.isNull()) return;
    if (!isNum(v)) { bad = true; return; }
    double d = v.as<double>();
    if (!finiteD(d) || d > FLT_MAX_SLOP || d < -FLT_MAX_SLOP) { bad = true; return; }
    if (d >  FLT_MAX_D) d =  FLT_MAX_D;
    if (d < -FLT_MAX_D) d = -FLT_MAX_D;
    o = (float)d;
}

static bool readBool(JsonVariantConst v, bool def) {
    if (v.isNull()) return def;
    if (v.is<bool>()) return v.as<bool>();
    if (isNum(v)) return v.as<double>() != 0.0;
    return def;
}

static void readStr(JsonVariantConst v, char* dst, size_t cap) {
    copyStr(dst, cap, v.is<const char*>() ? v.as<const char*>() : "");
}

// -----------------------------------------------------------------------------
// Names
// -----------------------------------------------------------------------------
// The one definition of what a profile name may contain. Both the sanitizer and
// the fits-check read it, so they can never drift apart.
static bool nameCharKept(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
           (c >= '0' && c <= '9') || c == '_' || c == '-';
}

bool sanitizeProfileName(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return false;
    size_t k = 0;
    if (src) {
        for (size_t i = 0; src[i] != '\0' && k + 1 < cap; i++) {
            // dropping '/' and '.' also kills traversal
            if (nameCharKept(src[i])) dst[k++] = src[i];
        }
    }
    dst[k] = '\0';
    return k > 0;
}

bool profileNameFits(const char* src) {
    if (!src) return false;
    size_t k = 0;
    for (size_t i = 0; src[i] != '\0'; i++) {
        if (nameCharKept(src[i])) k++;
    }
    return k > 0 && k <= PROFILE_NAME_MAX;
}

// -----------------------------------------------------------------------------
// Save consent
// -----------------------------------------------------------------------------
bool profileSaveNeedsConsent(bool fileLoaded, uint8_t skippedOnLoad,
                             bool fileExists, bool force) {
    if (force) return false;
    if (skippedOnLoad > 0) return true;
    if (!fileLoaded && fileExists) return true;
    return false;
}

// See profile_codec.h. Pure so the clamp that guards a frozen invariant is
// testable exhaustively (8 rows) instead of by inspection: profiles.cpp needs
// FFat and cannot compile natively. profileLo tightens unconditionally; the one
// dangerous direction -- incumbent listening, profile asking for normal mode --
// needs allowNormal, and nothing else in the firmware supplies it.
bool effectiveListenOnly(bool profileLo, bool incumbentLo, bool allowNormal) {
    return profileLo || (incumbentLo && !allowNormal);
}

// See profile_codec.h. Pure for the same reason effectiveListenOnly() is: this
// decides whether the firmware REWRITES the owner's profile file, and the four
// inputs have to be checked exhaustively rather than by reading applyCanParams.
bool listenOnlyConvergeNeeded(bool fileLoaded, uint8_t skippedOnLoad,
                              bool fileListenOnly, bool effectiveLo) {
    return fileLoaded && skippedOnLoad == 0 && !fileListenOnly && effectiveLo;
}

// See profile_codec.h. Pure decision so begin()'s legacy-scratch phase is
// testable at all: profiles.cpp needs FFat and cannot compile natively.
LegacyScratchOp legacyScratchPlan(bool heldFromSelf, bool targetExists,
                                  bool oldExists, bool tmpExists) {
    if (heldFromSelf || targetExists) return LEGACY_NONE;
    if (oldExists) return LEGACY_RESCUE_OLD;
    if (tmpExists) return LEGACY_RESCUE_TMP;
    return LEGACY_NONE;
}

// -----------------------------------------------------------------------------
// Synthetic PID assignment
// -----------------------------------------------------------------------------
static bool pidTaken(const ChannelDef* defs, size_t n, uint32_t pid) {
    for (size_t i = 0; i < n; i++) {
        if (defs[i].outPid == pid) return true;
    }
    return false;
}

// Lowest CHANNEL_PID_BASE + k not already used. Deterministic, so a profile
// without explicit pids always lands on the same ids. 0 = none available.
static uint32_t freePid(const ChannelDef* defs, size_t n) {
    for (uint32_t k = 0; k < 256; k++) {
        uint32_t pid = CHANNEL_PID_BASE + k;
        if (!pidTaken(defs, n, pid)) return pid;
    }
    return 0;
}

// -----------------------------------------------------------------------------
// Parse
// -----------------------------------------------------------------------------
static bool parseChannel(JsonVariantConst v, ChannelDef& d) {
    if (!v.is<JsonObjectConst>()) return false;
    JsonObjectConst o = v.as<JsonObjectConst>();

    memset(&d, 0, sizeof(d));
    bool bad = false;
    uint32_t u = 0;

    if (!readU32(o["sourceId"], d.sourceId)) return false;    // REQUIRED

    readUInt(o["startBit"],  false, 0, 0, 63, u, bad);  d.startBit  = (uint8_t)u;
    readUInt(o["bitLength"], true,  0, 1, 32, u, bad);  d.bitLength = (uint8_t)u;
    readUInt(o["outBytes"],  false, 2, 1, 4,  u, bad);  d.outBytes  = (uint8_t)u;

    readFloat(o["scale"],   1.0f, d.scale,   bad);
    readFloat(o["offset"],  0.0f, d.offset,  bad);
    readFloat(o["clampLo"], 0.0f, d.clampLo, bad);
    readFloat(o["clampHi"], 0.0f, d.clampHi, bad);
    readFloat(o["outMul"],  1.0f, d.outMul,  bad);
    if (bad) return false;

    d.enabled   = readBool(o["enabled"],   true);
    d.bigEndian = readBool(o["bigEndian"], true);
    d.isSigned  = readBool(o["signed"],    false);
    d.outSigned = readBool(o["outSigned"], false);

    readStr(o["name"], d.name, sizeof(d.name));
    readStr(o["unit"], d.unit, sizeof(d.unit));

    d.outPid = 0;                        // 0 (or unreadable) => auto-assign
    readU32(o["outPid"], d.outPid);
    // A hand-written outPid outside the reserved synthetic window (a real bus
    // id, say 514/0x202) would make the decoded frame collide with the raw
    // forward of that same id inside RaceChrono -- two different meanings under
    // one channel. That is corruption, not owner preference, so it falls back to
    // auto-assignment rather than skipping the channel's real data.
    if (!ChannelEngine::pidInRange(d.outPid)) d.outPid = 0;

    return ChannelEngine::validDef(d);
}

ProfileParseResult parseProfile(const char* buf, size_t len,
                                ProfileMeta& meta, ChannelDef* out, size_t maxOut) {
    ProfileParseResult r;
    r.ok              = false;
    r.nChannels       = 0;
    r.nSkipped        = 0;
    r.pidAutoAssigned = false;

    meta.name[0]        = '\0';
    meta.canBitrateKbps = 500;
    meta.listenOnly     = true;
    memset(&meta.steerZero, 0, sizeof(meta.steerZero));

    if (!buf || len == 0) return r;

    // Bounded by construction: the caller caps `len`, and ArduinoJson's default
    // nesting limit (10) stops a pathological "[[[[..." from eating the stack.
    JsonDocument doc;
    if (deserializeJson(doc, buf, len) != DeserializationError::Ok) return r;
    if (!doc.is<JsonObjectConst>()) return r;
    JsonObjectConst root = doc.as<JsonObjectConst>();

    char rawName[sizeof(meta.name)];
    readStr(root["name"], rawName, sizeof(rawName));
    if (!sanitizeProfileName(meta.name, sizeof(meta.name), rawName)) meta.name[0] = '\0';

    bool metaBad = false;
    uint32_t br = 500;
    readUInt(root["canBitrate"], false, 500, 1, 65535, br, metaBad);
    meta.canBitrateKbps = metaBad ? 500 : (uint16_t)br;
    meta.listenOnly     = readBool(root["listenOnly"], true);

    // Optional, and tolerant like the bools: anything malformed means "absent"
    // (the default binding) rather than rejecting a profile whose channels are fine.
    JsonVariantConst szv = root["steerZero"];
    if (szv.is<bool>()) {
        meta.steerZero.off = !szv.as<bool>();
    } else if (szv.is<JsonObjectConst>()) {
        JsonObjectConst sz = szv.as<JsonObjectConst>();
        SteerZeroConfig c;
        memset(&c, 0, sizeof(c));
        readStr(sz["steer"], c.steer, sizeof(c.steer));
        readStr(sz["left"],  c.left,  sizeof(c.left));
        readStr(sz["right"], c.right, sizeof(c.right));
        if (c.steer[0] && c.left[0] && c.right[0]) meta.steerZero = c;
    }

    // Absent "channels" = empty table (a raw-forward-only profile is legal).
    // Present but not an array = malformed file, not an empty one.
    JsonVariantConst ch = root["channels"];
    if (!ch.isNull() && !ch.is<JsonArrayConst>()) return r;

    if (!out || maxOut == 0) { r.ok = true; return r; }   // meta-only parse
    if (maxOut > 255) maxOut = 255;                       // keep counters in uint8_t

    if (ch.is<JsonArrayConst>()) {
        for (JsonVariantConst e : ch.as<JsonArrayConst>()) {
            ChannelDef d;
            bool keep = (size_t)r.nChannels < maxOut && parseChannel(e, d);
            if (keep) {
                if (d.outPid == 0 || pidTaken(out, r.nChannels, d.outPid)) {
                    uint32_t pid = freePid(out, r.nChannels);
                    if (pid == 0) keep = false;
                    else {
                        d.outPid          = pid;
                        r.pidAutoAssigned = true;
                    }
                }
            }
            if (keep) out[r.nChannels++] = d;
            else if (r.nSkipped < 255) r.nSkipped++;
        }
    }

    r.ok = true;
    return r;
}

// -----------------------------------------------------------------------------
// Serialize
// -----------------------------------------------------------------------------
// Written by hand rather than through ArduinoJson, for one reason: FLOAT
// PRECISION. ArduinoJson stores a lossless-as-float value as a float and prints
// it with 6 decimal places, so scale 1/360 comes back as 0.002778 -- a 8e-5
// relative shift that visibly changes decoded speed. A profile that drifts every
// time it is saved would quietly undo the owner's tuning (CAMPAIGN decision 8
// requires the opposite), so the writer prints %.9g, the precision at which a
// float round-trips exactly. Parsing -- the side that faces hostile input -- is
// still ArduinoJson's job.
//
// One channel per line: these files are meant to be hand-edited.
// -----------------------------------------------------------------------------

// Bounded append that always reports the FULL length it would have written, so
// one code path both measures (out == nullptr) and fills.
struct Sink {
    char*  out;
    size_t cap;   // buffer size including the NUL
    size_t len;   // bytes needed so far, excluding the NUL
};

static void emit(Sink& s, const char* fmt, ...) {
    char*  dst  = 0;
    size_t room = 0;
    if (s.out && s.cap > 0 && s.len < s.cap) {
        dst  = s.out + s.len;
        room = s.cap - s.len;
    }
    va_list ap;
    va_start(ap, fmt);
    int nb = vsnprintf(dst, room, fmt, ap);   // (0, 0) is a legal measure-only call
    va_end(ap);
    if (nb > 0) s.len += (size_t)nb;
}

// Channel names and units are free-form (profile files, and I3's API), so they
// must be escaped -- an unescaped quote would produce a file that no longer
// parses, silently reverting the profile to the built-in seed on next boot.
static void emitJsonStr(Sink& s, const char* v) {
    emit(s, "\"");
    for (const char* p = v; p && *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\')            emit(s, "\\%c", (int)c);
        else if (c == '\n')                   emit(s, "\\n");
        else if (c == '\r')                   emit(s, "\\r");
        else if (c == '\t')                   emit(s, "\\t");
        else if (c < 0x20 || c == 0x7F)       emit(s, "\\u%04X", (unsigned)c);
        else                                  emit(s, "%c", (int)c);
    }
    emit(s, "\"");
}

static void emitFloat(Sink& s, float v) {
    // JSON has no NaN/Infinity. validDef already rejects non-finite defs, so
    // this only guards a caller that bypassed it.
    if (!finiteD((double)v)) { emit(s, "0"); return; }
    emit(s, "%.9g", (double)v);
}

size_t serializeProfile(const ProfileMeta& meta,
                        const ChannelDef* defs, size_t n,
                        char* out, size_t cap) {
    if (out && cap > 0) out[0] = '\0';
    if (!defs) n = 0;
    if (n > ChannelEngine::MAX_CHANNELS) n = ChannelEngine::MAX_CHANNELS;

    Sink s;
    s.out = out;
    s.cap = cap;
    s.len = 0;

    emit(s, "{\"name\":");
    emitJsonStr(s, meta.name);
    emit(s, ",\"canBitrate\":%u,\"listenOnly\":%s,",
         (unsigned)meta.canBitrateKbps, meta.listenOnly ? "true" : "false");
    const SteerZeroConfig& z = meta.steerZero;
    if (z.off) {
        emit(s, "\"steerZero\":false,");
    } else if (z.steer[0] && (strcmp(z.steer, STEER_ZERO_DEF_STEER) ||
                              strcmp(z.left,  STEER_ZERO_DEF_LEFT)  ||
                              strcmp(z.right, STEER_ZERO_DEF_RIGHT))) {
        emit(s, "\"steerZero\":{\"steer\":");  emitJsonStr(s, meta.steerZero.steer);
        emit(s, ",\"left\":");                  emitJsonStr(s, meta.steerZero.left);
        emit(s, ",\"right\":");                 emitJsonStr(s, meta.steerZero.right);
        emit(s, "},");
    }
    emit(s, "\n\"channels\":[\n");

    for (size_t i = 0; i < n; i++) {
        const ChannelDef& d = defs[i];
        emit(s, i ? ",\n{\"name\":" : "{\"name\":");
        emitJsonStr(s, d.name);
        emit(s, ",\"enabled\":%s",   d.enabled ? "true" : "false");
        emit(s, ",\"sourceId\":%lu", (unsigned long)d.sourceId);
        emit(s, ",\"startBit\":%u",  (unsigned)d.startBit);
        emit(s, ",\"bitLength\":%u", (unsigned)d.bitLength);
        emit(s, ",\"bigEndian\":%s", d.bigEndian ? "true" : "false");
        emit(s, ",\"signed\":%s",    d.isSigned ? "true" : "false");
        emit(s, ",\"scale\":");      emitFloat(s, d.scale);
        emit(s, ",\"offset\":");     emitFloat(s, d.offset);
        emit(s, ",\"clampLo\":");    emitFloat(s, d.clampLo);
        emit(s, ",\"clampHi\":");    emitFloat(s, d.clampHi);
        emit(s, ",\"outMul\":");     emitFloat(s, d.outMul);
        emit(s, ",\"outBytes\":%u",  (unsigned)d.outBytes);
        emit(s, ",\"outSigned\":%s", d.outSigned ? "true" : "false");
        emit(s, ",\"outPid\":%lu",   (unsigned long)d.outPid);
        emit(s, ",\"unit\":");
        emitJsonStr(s, d.unit);
        emit(s, "}");
    }

    emit(s, "\n]}\n");
    return s.len;
}
