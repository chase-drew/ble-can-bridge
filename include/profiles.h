#ifndef PROFILES_H
#define PROFILES_H

#include <Arduino.h>
#include "channel_engine.h"
#include "profile_codec.h"
#include "profile_seed.h"
#include "usb8dev.h"   // BitratePreset

// =============================================================================
// Profile storage — the active car profile, loaded at boot
// =============================================================================
// Profiles live as human-editable JSON at /profiles/<name>.json on the internal
// FAT partition; the active profile's NAME lives in NVS via settings.
//
// Boot contract, in order of preference:
//   1. built-in mazda_nd2 seed into the engine  (always, first)
//   2. /profiles/<active>.json loaded over it   (only if it parses)
// Every failure — no FAT, no file, bad size, out of memory, corrupt JSON —
// simply leaves step 1 in place, which is the configuration validated in I1.
// Nothing here loops, waits, or touches external hardware, so it cannot hang
// setup(); a boot-looping OTA device is not remotely recoverable.
//
// A corrupt profile is NEVER auto-repaired or auto-deleted: it is the owner's
// evidence of what went wrong, and it is the only copy of their tuning.
// =============================================================================

#define PROFILE_DIR "/profiles"

// One entry of the on-disk profile listing (name is the filename stem).
struct ProfileEntry {
    char     name[24];
    uint32_t bytes;
};

class Profiles {
public:
    // Reads larger than this are treated as corrupt rather than parsed. A
    // 32-channel profile serializes to roughly 5 KB.
    static const size_t MAX_JSON = 16 * 1024;

    // A write needs room for the document plus FAT slack; below this the write
    // fails cleanly instead of producing a truncated file.
    static const size_t WRITE_HEADROOM = 8192;

    // Call AFTER settings.begin(). Mounts FFat, populates the engine.
    void begin();

    // Called from loop() every iteration. Two flag reads in the common case;
    // the only work it ever does is the listen-only converge write (see
    // listenOnlyConvergeNeeded), rate-limited and attempt-capped.
    void task();

    // Did FFat mount? Every filesystem path checks this first.
    static bool storageReady();

    const char* activeName()  const { return _active; }
    bool        fileLoaded()  const { return _fileLoaded; }   // parsed from FS?
    uint16_t    bitrateKbps() const { return _meta.canBitrateKbps; }
    bool        listenOnly()  const { return _meta.listenOnly; }

    // Channels the ACTIVE file contained but which failed validation. Non-zero
    // means the live table is a strict subset of the file, so re-serializing it
    // (any save) would destroy the owner's rejected channel AND every unknown
    // key the codec promises to preserve. Callers must therefore treat a save
    // as a take-over of the file and get explicit consent first.
    uint8_t     skippedOnLoad() const { return _skippedOnLoad; }

    // Did the last active-profile NVS write take? A failure means the next
    // boot comes up on the PREVIOUS profile, so the API reports it instead of
    // letting the owner find out after a reboot. True until something fails.
    bool        lastNvsOk()     const { return _nvsOk; }

    // Active bitrate as a driver preset (anything unrecognized -> 500k).
    BitratePreset bitratePreset() const;

    // Keep the profile's CAN params converged with a /api/can edit, so a reboot
    // does not silently revert the owner's change. Persists only when the boot
    // actually loaded a file (otherwise settings-NVS stays the single source of
    // truth, exactly as in v1.0.0, and a hand-edited file is left alone).
    void setCanParams(BitratePreset preset, bool listenOnly);

    // Serialize the live engine table + meta to /profiles/<active>.json.
    bool saveActive();

    // Owner's steering auto-zero toggle: on = the default binding, off = the
    // "steerZero": false opt-out. RAM + engine only; the caller saves.
    void setSteerZeroOn(bool on);
    bool steerZeroOff() const { return _meta.steerZero.off; }

    // -------------------------------------------------------------------------
    // Profile management (I3). Every one of these is reachable ONLY from an HTTP
    // handler, and handlers run on the Arduino loop task -- the same task that
    // calls channelEngine.process(). Engine mutation and decode are therefore
    // serialized by construction, which is why none of this needs a lock.
    // -------------------------------------------------------------------------

    // Switch the active profile. The candidate file is read and parsed in FULL
    // before anything is mutated: on any failure the engine, the meta and the
    // active name are exactly as they were. Applies the profile's CAN params
    // (reopening the channel only if they actually changed), mirroring boot.
    //
    // allowNormal is the caller's consent for the one dangerous direction and
    // defaults to refusing it: without it a profile carrying listenOnly:false
    // is CLAMPED to listen-only by applyCanParams(). Additive default arg.
    bool activate(const char* name, bool allowNormal = false);

    // Write a NEW profile holding the built-in seed table plus the CAN params
    // in force right now. Refuses to overwrite. Does NOT switch active.
    bool createProfile(const char* name);
    // Byte-for-byte copy (so unknown keys survive). Refuses to overwrite.
    bool duplicateProfile(const char* from, const char* to);
    // Refuses to overwrite; follows the active pointer when renaming it.
    bool renameProfile(const char* from, const char* to);
    // Refuses to delete the active profile -- activate another one first.
    bool deleteProfile(const char* name);

    // Fill out[] with up to maxOut on-disk profiles; returns how many.
    size_t listProfiles(ProfileEntry* out, size_t maxOut);

    bool   profileExists(const char* name);

    // Is an interrupted write holding the ONLY complete copy of a profile? True
    // means /profiles/<name>.json is ABSENT while its "<path>.~old" scratch still
    // holds the owner's bytes -- so ANY write to that name destroys them:
    // fsWriteAtomic removes the scratch before it renames. Every writer treats it
    // exactly like an existing file: refuse, or ask for explicit consent. A
    // reboot is the designed recovery -- begin() retries the rename.
    //
    // The no-argument form asks about the ACTIVE profile, where the engine is
    // running the built-in seed instead of the held copy, and additionally
    // honours an older firmware's global legacy scratch (~old.json or
    // ~tmp.json -- the deployed I2 writer only ever produced the latter), which
    // begin() only ever rescues onto the active profile, so only it may claim
    // those bytes.
    //
    // Derived from the filesystem rather than latched by begin() on purpose: the
    // same state also arises at RUN time, when fsWriteAtomic's swap rename AND
    // its restore rename both fail, which no boot-time flag could see. Read-only
    // and bounded -- one stat when the file is there -- so it is safe on the GET
    // paths that report it.
    bool   scratchHeld() const;
    bool   profileScratchHeld(const char* name);

    // Whole profile file into a fresh NUL-terminated heap buffer (caller
    // free()s it) -- used by export. False if absent/empty/oversized.
    bool   readProfile(const char* name, char*& buf, size_t& len);
    // Import: writes the owner's EXACT bytes (unknown keys and all). The caller
    // validates them first; this is only the storage step.
    bool   writeProfileBytes(const char* name, const char* buf, size_t len);

    // Serialize the LIVE table + meta into a fresh heap buffer (caller free()s
    // it). Export falls back to this when the active profile has no file yet.
    bool   serializeActive(char*& buf, size_t& len);

    // Parse-check raw profile bytes without touching any state. Lets the import
    // endpoint apply exactly the rules the loader would. mOut is optional and
    // additive: it returns the meta the document would apply (CAN params), which
    // the listen-only consent gate needs before anything is written.
    ProfileParseResult validate(const char* buf, size_t len, ProfileMeta* mOut = nullptr);

    // Free space on the profile filesystem, for the pre-write guard.
    static size_t freeBytes();

    // Push the active profile's CAN params onto the driver. PUBLIC because it is
    // the listen-only choke point every applier must route through -- boot
    // included (main.cpp), which is why this is not private any more. See the
    // definition and effectiveListenOnly().
    void applyCanParams(bool allowNormal);

private:
    ProfileMeta _meta;
    char        _active[24]   = PROFILE_DEFAULT_NAME;
    bool        _fileLoaded   = false;
    uint8_t     _skippedOnLoad = 0;
    bool        _nvsOk        = true;

    // Listen-only converge (see listenOnlyConvergeNeeded). applyCanParams()
    // ARMS this; task() performs the write, because applyCanParams runs from
    // setup() and the boot path writes nothing.
    bool        _convergePending = false;
    uint8_t     _convergeTries   = 0;
    uint32_t    _convergeLastMs  = 0;
    static const uint8_t  CONVERGE_MAX_TRIES = 5;
    static const uint32_t CONVERGE_RETRY_MS  = 5000;

    // Staging buffer for load/save. Static (~2.5 KB .bss) rather than stack:
    // begin() runs on the Arduino setup task, and 2.5 KB of ChannelDefs is more
    // than that stack should carry.
    static ChannelDef _scratch[ChannelEngine::MAX_CHANNELS];

    bool loadFromFile(const char* path);
    void persistActiveName();
    bool writeProfileFile(const char* path, const ProfileMeta& m,
                          const ChannelDef* defs, size_t n);

    // The only places that touch the filesystem.
    static bool fsExists(const char* path);
    static void fsMkdir(const char* path);
    static bool fsWriteAtomic(const char* path, const char* buf, size_t len);
    // Whole file into a fresh NUL-terminated heap buffer; caller free()s it.
    static bool fsReadAll(const char* path, size_t maxLen, char*& buf, size_t& len);
    static bool fsRemove(const char* path);
    static bool fsRename(const char* from, const char* to);
    static size_t fsFreeBytes();
    static size_t fsList(const char* dir, ProfileEntry* out, size_t maxOut);
    // Listing that does NOT filter the "~" scratch names or the ".json" suffix —
    // rescueSweep() has to see exactly what fsList() hides. Bounded.
    static const size_t RAW_NAME_MAX = 40;   // 23-char stem + ".json" + ".~tmp"
    static size_t fsListRaw(const char* dir, char (*out)[RAW_NAME_MAX], size_t maxOut);

    // Promote orphaned "<name>.json.~old" onto absent targets and drop
    // "<name>.json.~tmp" beside targets that exist. begin() sweeps FFat.
    static void rescueSweep(const char* dir);

    static void pathFor(char* dst, size_t cap, const char* name);
    // Interrupted-write recovery / cleanup for ONE profile path. Scratch files
    // are per target ("<path>.~tmp" / "<path>.~old"): a global pair let a crash
    // while writing profile B be recovered onto profile A at the next boot.
    static void rescueTarget(const char* path);
    static void dropScratch(const char* path);
    // See scratchHeld(). `legacy` is only ever true for the active profile.
    static bool scratchHeldAtPath(const char* path, bool legacy);
};

extern Profiles profiles;

#endif // PROFILES_H
