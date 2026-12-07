#ifndef PROFILE_CODEC_H
#define PROFILE_CODEC_H

#include <stdint.h>
#include <stddef.h>
#include "channel_engine.h"

// =============================================================================
// Profile JSON codec
// =============================================================================
// Serializes / parses a car profile:
//
//   {
//     "name": "mazda_nd2",     // informational; the FILENAME STEM is identity
//     "canBitrate": 500,       // kbps; unknown value -> 500k when applied
//     "listenOnly": true,      // default TRUE (never transmit unless asked)
//     "steerZero": false,      // OPTIONAL steering auto-zero. Absent (or
//                              // malformed) = ON iff channels named Steering,
//                              // WheelFL and WheelFR exist; false = owner opt-out;
//                              // {"steer":..,"left":..,"right":..} = other names.
//                              // Written only when it differs from the default,
//                              // so existing profiles serialize byte-identically.
//     "channels": [ { ChannelDef fields... }, ... ]
//   }
//
// The schema is ADDITIVE-FROZEN from I2 on: unknown keys are ignored (forward
// compat) and every field has a documented default (backward compat), so a
// profile written by any firmware version loads on any other. Never rename or
// remove a key -- only add.
//
// Channel field defaults: name "", enabled true, startBit 0, bigEndian true,
// signed false, scale 1, offset 0, clampLo/Hi 0 (= no clamp), outMul 1,
// outBytes 2, outSigned false, unit "". sourceId and bitLength are REQUIRED.
// sourceId/outPid accept a JSON number or a "0x..." string (hand editing).
//
// Two ADDITIVE tightenings since I2 (both strictly widen what loads cleanly, so
// any file either codec version wrote still loads on the other):
//   * outPid outside CHANNEL_PID_BASE..+255 is treated as absent (auto-assigned)
//     instead of honoured -- a synthetic frame must never wear a real bus id.
//   * a float within 1e-7 relative of +/-FLT_MAX is clamped onto the rail rather
//     than skipped: %.9g of FLT_MAX prints just ABOVE it, so the old reader
//     dropped channels this very writer had produced.
//
// Hostile input is expected -- these files are meant to be edited by hand.
// Parsing arbitrary bytes never crashes and never leaves a half-applied table:
// a channel that fails validation is SKIPPED and counted, and the rest of the
// profile still loads.
//
// Pure C++ (ArduinoJson lives in the .cpp): the codec unit-tests natively.
// ArduinoJson is deliberately confined to this module -- web_server keeps its
// hand-rolled JSON.
// =============================================================================

struct ProfileMeta {
    char     name[24];         // sanitized profile name
    uint16_t canBitrateKbps;   // stored verbatim; mapped to a preset when applied
    bool     listenOnly;
    SteerZeroConfig steerZero;   // additive; zeroed = the default (see steer_zero.h)
};

struct ProfileParseResult {
    bool    ok;               // top-level shape valid; meta + channels extracted
    uint8_t nChannels;        // defs written to out[]
    uint8_t nSkipped;         // channel entries rejected (saturates at 255)
    bool    pidAutoAssigned;  // at least one outPid was auto-assigned
};

// Parse `len` bytes of JSON. Never crashes on arbitrary input.
// On !ok, meta gets the documented defaults and no defs are written.
// meta.name comes from the file's "name" (sanitized, may end up empty) -- the
// caller owns identity and should overwrite it with the filename stem.
ProfileParseResult parseProfile(const char* buf, size_t len,
                                ProfileMeta& meta, ChannelDef* out, size_t maxOut);

// Serialize to JSON text. Returns the byte count NEEDED (excluding the NUL),
// writing at most cap bytes (including the NUL) into out. Call with
// (nullptr, 0) to measure first. 0 means "could not serialize".
size_t serializeProfile(const ProfileMeta& meta,
                        const ChannelDef* defs, size_t n,
                        char* out, size_t cap);

// Profile names become filenames, so keep them boring: [A-Za-z0-9_-] only
// (anything else is dropped, which also defuses "../" traversal), truncated to
// cap-1 chars, always NUL-terminated. Returns false if nothing survived, in
// which case the caller substitutes a default.
bool sanitizeProfileName(char* dst, size_t cap, const char* src);

// Longest profile name that survives sanitizing intact (name buffers are 24).
#define PROFILE_NAME_MAX 23

// True when src sanitizes to a non-empty name that FITS without truncation.
// sanitizeProfileName truncates instead of refusing, which is right on the boot
// path -- hostile NVS must still yield a usable name -- but at an API door two
// long names silently collapse onto the same file. Enforce this there instead,
// and leave the boot path's semantics exactly as they are.
bool profileNameFits(const char* src);

// Should saving the live channel table over the active profile FILE be blocked
// pending explicit consent? Two states say yes:
//   * skippedOnLoad > 0 -- the live table is a strict SUBSET of the file, so a
//     save drops the owner's unparsed channels and every unknown key.
//   * !fileLoaded && fileExists -- the file is there but did not load at all
//     (corrupt, oversized, or every channel rejected), so a save REPLACES the
//     owner's only copy with the live/seed table.
// force is the owner's explicit yes. First boot (no file at all) is never
// blocked: there is nothing to lose.
bool profileSaveNeedsConsent(bool fileLoaded, uint8_t skippedOnLoad,
                             bool fileExists, bool force);

// The listen-only choke point, guarding a FROZEN default. Every application of
// profile CAN params to the adapter computes the effective mode here: the
// profile may TIGHTEN to listen-only but may never LOOSEN past the incumbent
// without explicit consent. incumbentLo is the NVS value at boot (main.cpp
// applies it before profiles) and the LIVE adapter mode at runtime; allowNormal
// is this one request's consent, granted through a 409 the owner answered. A
// file alone -- imported, renamed, duplicated or rescued -- must never make the
// adapter ACK on the car's bus, and the doors that ask for consent are UX on top
// of this: they explain the clamp, they do not create it.
//
// Consequences, both intended: a runtime allowNormal consent does not survive a
// reboot (boot has no per-request consent, so it returns to the NVS record);
// persistent normal mode is /api/can listenOnly=0, which writes NVS.
bool effectiveListenOnly(bool profileLo, bool incumbentLo, bool allowNormal);

// Should the clamp be written BACK into the profile file? The clamp above lives
// in RAM, and RAM does not survive a rollback: an older firmware applies the
// file's listenOnly unconditionally, so a file that still says listenOnly:false
// is a bus-ACK waiting for the next automatic downgrade. Converging the file is
// what closes that, and the conditions are narrow on purpose:
//
//   fileLoaded          -- there IS a file, and it parsed. Nothing to converge
//                          when the built-in seed is running.
//   skippedOnLoad == 0  -- the live table is the WHOLE file. With unparsed
//                          channels a rewrite would destroy the owner's rejected
//                          channels and every unknown key the codec preserves;
//                          the RAM clamp holds instead and the flash tooling's
//                          pre-check refuses risky downgrades. Layered by design.
//   !fileListenOnly     -- the file asks for normal mode...
//   effectiveListenOnly -- ...and the clamp said no. A consented session
//                          (allowNormal) is NOT clamped, so it never converges:
//                          the file legitimately holds the owner's choice until
//                          the next unconsented boot clamps it again.
bool listenOnlyConvergeNeeded(bool fileLoaded, uint8_t skippedOnLoad,
                              bool fileListenOnly, bool effectiveLo);

// What begin()'s LEGACY-scratch phase must do with the GLOBAL scratch names
// (/profiles/~tmp.json, /profiles/~old.json). The deployed I2 writer's sequence
// is: open ~tmp.json -> write -> close -> remove(target) -> rename(~tmp,
// target), and it never writes ~old.json. It opens the scratch BEFORE it knows
// whether a target exists, so target-ABSENT + ~tmp.json present has two
// reachable shapes, not one:
//   * ~tmp COMPLETE -- crashed between close and rename. The owner's only copy.
//   * ~tmp PARTIAL  -- crashed mid-write (e.g. during the first-boot seed write,
//     the only writer that runs with no target on disk).
// The plan RESCUES both without inspecting content, deliberately: complete vs
// truncated cannot be told apart without parsing, and never-auto-delete outranks
// a cosmetic banner. A truncated promote fails loadFromFile cleanly (the file is
// KEPT), the seed runs, and the page shows fileUnparsed with force=1 as the
// documented recovery -- and in the only reachable partial-tmp scenarios that
// file never held owner data, so force=1 loses nothing.
// ~old.json is still honoured first: if a writer that moves the previous copy
// aside ever produced both, the moved-aside copy is the known-good bytes (the
// same preference rescueTarget() has for per-target names). heldFromSelf means
// phase 1 (per-target scratch) is already holding a copy -- legacy bytes are
// OLDER and must not displace it.
enum LegacyScratchOp : uint8_t { LEGACY_NONE = 0, LEGACY_RESCUE_OLD, LEGACY_RESCUE_TMP };
LegacyScratchOp legacyScratchPlan(bool heldFromSelf, bool targetExists,
                                  bool oldExists, bool tmpExists);

#endif // PROFILE_CODEC_H
