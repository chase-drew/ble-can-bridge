#include "profiles.h"
#include "settings.h"
#include <FFat.h>
#include <stdlib.h>

Profiles profiles;
static bool s_fsOk = false;   // FFat mounted (begin())

ChannelDef Profiles::_scratch[ChannelEngine::MAX_CHANNELS];

// -----------------------------------------------------------------------------
// Filesystem seam
// -----------------------------------------------------------------------------
// Every FFat call in the module lives in these functions. All of them are
// bounded and failure-tolerant: no retries, no waiting on hardware. The only
// format is FFat.begin(true)'s format-on-first-mount-failure in begin().
// -----------------------------------------------------------------------------
bool Profiles::fsExists(const char* path) {
    return FFat.exists(path);
}

void Profiles::fsMkdir(const char* path) {
    // Result ignored on purpose: already-exists and read-only both just mean
    // the load/save below will fail cleanly and we keep the built-in seed.
    if (!FFat.exists(path)) FFat.mkdir(path);
}

bool Profiles::fsReadAll(const char* path, size_t maxLen, char*& buf, size_t& len) {
    buf = 0;
    len = 0;

    File f = FFat.open(path, FILE_READ);
    if (!f) return false;

    size_t sz = f.size();
    if (sz == 0 || sz > maxLen) { f.close(); return false; }   // empty/huge = corrupt

    char* p = (char*)malloc(sz + 1);
    if (!p) { f.close(); return false; }

    size_t got = f.read((uint8_t*)p, sz);
    f.close();
    if (got != sz) { free(p); return false; }

    p[sz] = '\0';
    buf = p;
    len = sz;
    return true;
}

bool Profiles::fsRemove(const char* path) {
    return FFat.remove(path);
}

bool Profiles::fsRename(const char* from, const char* to) {
    return FFat.rename(from, to);
}

size_t Profiles::fsFreeBytes() {
    return (size_t)FFat.freeBytes();
}

// Directory listing. Bounded by maxOut, skips the writer's own ~temp files, and
// strips the directory prefix + ".json" so callers see the filename STEM (which
// is profile identity).
size_t Profiles::fsList(const char* dir, ProfileEntry* out, size_t maxOut) {
    if (!out || maxOut == 0) return 0;

    File d = FFat.open(dir);
    if (!d) return 0;

    size_t n = 0;
    File f = d.openNextFile();
    while (f && n < maxOut) {
        const char* nm = f.name();
        uint32_t    sz = (uint32_t)f.size();
        if (nm) {
            const char* slash = strrchr(nm, '/');
            if (slash) nm = slash + 1;
            size_t l = strlen(nm);
            // Only *.json, and never the atomic-write scratch files.
            if (nm[0] != '~' && l > 5 && strcmp(nm + l - 5, ".json") == 0) {
                size_t stem = l - 5;
                if (stem < sizeof(out[n].name)) {
                    memcpy(out[n].name, nm, stem);
                    out[n].name[stem] = '\0';
                    out[n].bytes      = sz;
                    n++;
                }
            }
        }
        f = d.openNextFile();
    }
    return n;
}

// Raw listing: every name, scratch included. fsList() deliberately hides the
// "~" names, which is right for a selector and useless for the sweep that has
// to clean them up.
size_t Profiles::fsListRaw(const char* dir, char (*out)[RAW_NAME_MAX], size_t maxOut) {
    if (!out || maxOut == 0) return 0;
    size_t n = 0;

    File d = FFat.open(dir);
    if (!d) return 0;
    File f = d.openNextFile();
    while (f && n < maxOut) {
        const char* nm = f.name();
        if (nm) {
            const char* slash = strrchr(nm, '/');
            if (slash) nm = slash + 1;
            if (strlen(nm) < RAW_NAME_MAX) strlcpy(out[n++], nm, RAW_NAME_MAX);
        }
        f = d.openNextFile();
    }
    return n;
}

// Write to a temp file, then swap it in.
//
// The I2 version removed the target BEFORE it knew the temp file was intact,
// and FFat's write() returns the requested length even on a full partition (the
// ENOSPC only surfaces at close()) -- so a full disk destroyed the good profile
// and left a 0-byte replacement. The sequence below never has fewer than one
// complete copy of the profile on disk:
//
//   1. write ~tmp, close, then RE-STAT it and require size == len. This is the
//      only honest proof the bytes landed.
//   2. move the current file aside to ~old  (target now absent, ~old good)
//   3. rename ~tmp onto the target          (target good, ~old redundant)
//   4. drop ~old
//
// A power cut between 2 and 3 is the one window with no file at the target
// path, and begin() recovers exactly that case from ~old before falling back to
// the seed. Every step is a bounded FatFs op: no retries, no waiting, no
// formatting.
//
// Rollback note: these scratch names are PER TARGET ("<path>.~tmp/.~old"), and
// an older firmware only ever looked at the global /profiles/~old.json. So a
// power cut here followed by a rollback to I2 leaves the owner's bytes on disk
// but INVISIBLE to that firmware: fsList skips every "~" name, so the profile
// reads as missing and the seed runs. Nothing crashes and nothing is deleted --
// re-flashing this firmware rescues those bytes at the next boot -- but the
// window is a data-VISIBILITY gap across a downgrade, not a data-loss one.
//
// Write the whole buffer, close, and report the size the FILESYSTEM ends up
// believing -- the reopen is the only honest proof the bytes landed (FatFs
// surfaces ENOSPC at close, not at write). 0 means the file is not usable.
static size_t fsPutWhole(const char* path, const char* buf, size_t len) {
    File f = FFat.open(path, FILE_WRITE);
    if (!f) return 0;
    size_t put = f.write((const uint8_t*)buf, len);
    f.close();
    if (put != len) return 0;
    File   v   = FFat.open(path, FILE_READ);
    size_t vsz = v ? (size_t)v.size() : 0;
    if (v) v.close();
    return vsz;
}

bool Profiles::fsWriteAtomic(const char* path, const char* buf, size_t len) {
    // Scratch names are PER TARGET. With one global pair, an interrupted write
    // to profile B left bytes that begin()'s rescue happily renamed onto the
    // ACTIVE profile -- where they parse, so the device booted decoding another
    // car while /status said the file loaded fine. Longest path here is
    // "/profiles/" + 23 + ".json" = 38 chars, + ".~tmp" = 43: inside 64.
    char tmp[64], old[64];
    snprintf(tmp, sizeof(tmp), "%s.~tmp", path);
    snprintf(old, sizeof(old), "%s.~old", path);

    if (len == 0) return false;
    // Refuse rather than half-write: this partition runs close to full.
    size_t freeB = fsFreeBytes();
    if (freeB < len + WRITE_HEADROOM) {
        log_w("[PROF] write %s refused: %u free, need %u",
              path, (unsigned)freeB, (unsigned)(len + WRITE_HEADROOM));
        return false;
    }

    fsRemove(tmp);                          // any leftover from a crashed write
    size_t vsz = fsPutWhole(tmp, buf, len);
    if (vsz != len) {
        log_w("[PROF] tmp short (%u/%u), keeping %s",
              (unsigned)vsz, (unsigned)len, path);
        fsRemove(tmp);
        return false;
    }

    fsRemove(old);                          // stale from an earlier crash
    bool hadTarget = fsExists(path);
    if (hadTarget && !fsRename(path, old)) { fsRemove(tmp); return false; }

    if (!fsRename(tmp, path)) {
        if (hadTarget) fsRename(old, path);      // put the original back
        fsRemove(tmp);
        return false;
    }

    if (hadTarget) fsRemove(old);
    return true;
}

bool Profiles::storageReady() {
    return s_fsOk;
}

void Profiles::pathFor(char* dst, size_t cap, const char* name) {
    snprintf(dst, cap, "%s/%s.json", PROFILE_DIR, name);
}

// Recover ONE profile from an interrupted write. fsWriteAtomic's only window
// with no file at the target path leaves the previous bytes in "<path>.~old",
// and those bytes are the owner's profile -- restoring them beats reverting the
// car to the built-in seed. Three bounded FatFs metadata ops, no retries, no
// waiting: a failure just leaves the scratch file for the next attempt.
void Profiles::rescueTarget(const char* path) {
    char old[64];
    snprintf(old, sizeof(old), "%s.~old", path);
    if (fsExists(path) || !fsExists(old)) return;
    log_w("[PROF] recovering %s from interrupted write", path);
    fsRename(old, path);
}

// Drop a profile's write scratch. Load-bearing, not tidiness: a stale
// "<name>.json.~old" left behind by a delete or a rename would be rescued back
// over that name the next time it is created or activated.
//
// The removes are CHECKED now: a scratch that would not go away is the exact
// state that resurrects a deleted profile at the next boot, and silently
// returning as if it had worked left nothing for anyone to look at.
void Profiles::dropScratch(const char* path) {
    char p[64];
    snprintf(p, sizeof(p), "%s.~tmp", path);
    bool okTmp = !fsExists(p) || fsRemove(p);
    snprintf(p, sizeof(p), "%s.~old", path);
    bool okOld = !fsExists(p) || fsRemove(p);
    if (!okTmp || !okOld) {
        log_w("[PROF] scratch for %s not fully dropped (tmp %s, old %s) -- a later "
              "rescue could resurrect it", path, okTmp ? "ok" : "STUCK",
              okOld ? "ok" : "STUCK");
    }
}

// Sweep a profile directory's leftover write scratch, for every name -- not
// just the active one. begin()'s phases only ever look at the ACTIVE profile,
// so an interrupted write to any OTHER profile left ".~old"/".~tmp" behind
// forever: dead clusters on a partition with ~13 KB free, and a ".~old" that
// rescueTarget() would only find if that profile were ever activated.
//
// Two deterministic passes over one bounded listing, so the answer does not
// depend on readdir order:
//   1. "<stem>.json.~old" with "<stem>.json" ABSENT -> promote it. Those bytes
//      are the owner's previous copy and the target has none.
//   2. "<stem>.json.~tmp" with "<stem>.json" PRESENT -> drop it. A complete
//      target plus a tmp means the swap did not finish; fsWriteAtomic already
//      removes exactly this file at the start of every write, and begin()'s
//      phase 1 has always done it for the active name. Nothing new is being
//      decided here, only applied to names begin() never looked at.
// Never touches the legacy GLOBAL names (~old.json / ~tmp.json): they end in
// ".json", not ".~old"/".~tmp", so they cannot match either pass. ⛔ That is
// what keeps legacy rescue an FFat-only, begin()-only affair.
void Profiles::rescueSweep(const char* dir) {
    static char names[32][RAW_NAME_MAX];
    size_t      n = fsListRaw(dir, names, 32);

    for (int pass = 0; pass < 2; pass++) {
        const char* suffix = pass == 0 ? ".~old" : ".~tmp";
        for (size_t i = 0; i < n; i++) {
            size_t l = strlen(names[i]);
            if (l <= 10 || strcmp(names[i] + l - 5, suffix) != 0) continue;
            size_t stem = l - 5;                       // "<name>.json"
            if (stem <= 5 || strncmp(names[i] + stem - 5, ".json", 5) != 0) continue;

            char scratch[80], target[80];
            snprintf(scratch, sizeof(scratch), "%s/%s", dir, names[i]);
            snprintf(target, sizeof(target), "%s/%.*s", dir, (int)stem, names[i]);

            bool exists = fsExists(target);
            if (pass == 0 && !exists) {
                log_w("[PROF] sweeping %s onto absent %s", scratch, target);
                fsRename(scratch, target);
            } else if (pass == 1 && exists) {
                log_i("[PROF] dropping stale %s", scratch);
                fsRemove(scratch);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// Boot
// -----------------------------------------------------------------------------
void Profiles::begin() {
    // Sanitize on READ, not just on write: whatever NVS hands back (hostile,
    // truncated, written by another firmware) must not become a path.
    if (!sanitizeProfileName(_active, sizeof(_active), settings.activeProfile())) {
        strlcpy(_active, PROFILE_DEFAULT_NAME, sizeof(_active));
    }

    _meta = nd2SeedMeta();
    strlcpy(_meta.name, _active, sizeof(_meta.name));
    // Adopt the CAN params this device is already persisting. Without this the
    // first-boot seed would write the built-in 500k/listen-only, reload it, and
    // (since a loaded file wins at boot) silently discard an owner's NVS bitrate
    // choice -- old NVS must keep working under new firmware. Pure getters, no
    // I/O: nothing added to the boot path's risk.
    uint32_t nvsKbps     = bitratePresetToKbps(settings.canBitrate());
    _meta.canBitrateKbps = (nvsKbps > 0 && nvsKbps <= 65535) ? (uint16_t)nvsKbps : 500;
    _meta.listenOnly     = settings.canListenOnly();
    _fileLoaded    = false;
    _skippedOnLoad = 0;

    // Baseline first. Every early return below is then a no-op that leaves the
    // engine holding the verified built-in table -- the exact I1 configuration.
    channelEngine.seedMazdaNd2();
    channelEngine.setSteerZero(_meta.steerZero);

    // Format-on-fail once: a blank/corrupt partition gets a fresh FAT, exactly
    // as v1.0.0's logger mount did.
    s_fsOk = FFat.begin(true);
    if (!s_fsOk) {
        log_w("[PROF] no filesystem, using built-in seed");
        return;
    }

    fsMkdir(PROFILE_DIR);

    // Sweep leftover per-target scratch for EVERY name, before the active-name
    // phases below look at anything. Deliberately first: for the active name the
    // sweep can only move the filesystem in the same direction phase 1 would
    // (promote a ".~old" onto an absent target; drop a ".~tmp" beside a target
    // that exists), and it is strictly more conservative than phase 1's
    // unconditional tmp remove -- so rescueHeld is still decided by phase 1
    // against the state phase 1 sees. For every OTHER name it is the only sweep
    // there is: begin() has never looked at them.
    rescueSweep(PROFILE_DIR);

    char path[64];
    pathFor(path, sizeof(path), _active);

    // Crash recovery for the one window in fsWriteAtomic where the target path
    // is briefly absent (see its comment). All bounded FatFs ops on internal
    // flash, all failure-tolerant: if any of them does not work we simply carry
    // on to the seed path below. Two phases, because the scratch naming changed:
    //
    //   1. LEGACY global names. The firmware deployed right now writes
    //      /profiles/~tmp.json and NEVER ~old.json -- its sequence is OPEN ~tmp
    //      -> write -> close -> remove(target) -> rename(~tmp, target), and its
    //      only writer was saveActive(), the active profile. It opens the scratch
    //      before it knows whether a target exists, so target ABSENT + ~tmp.json
    //      present has TWO reachable shapes: ~tmp COMPLETE (crashed between close
    //      and rename -- the owner's only copy) and ~tmp PARTIAL (crashed
    //      mid-write, which on a target-less disk means the first-boot seed
    //      write). Both are RESCUED, never removed, because complete and
    //      truncated cannot be told apart without parsing and never-auto-delete
    //      outranks a cosmetic banner: a truncated promote fails loadFromFile
    //      cleanly, the file is KEPT, the seed runs, and the page offers force=1
    //      -- and in the only reachable partial cases that file never held owner
    //      data. ~old.json is honoured first anyway, for a writer that moves the
    //      previous copy aside.
    //   2. PER-TARGET names, written by this firmware.
    //
    // rescueHeld means a scratch file is still the owner's ONLY complete copy
    // because its rename did not take -- either phase can set it, neither
    // clears it.
    char selfTmp[64], selfOld[64];
    snprintf(selfTmp, sizeof(selfTmp), "%s.~tmp", path);
    snprintf(selfOld, sizeof(selfOld), "%s.~old", path);

    // Phase 1: this firmware's own per-target scratch. First, so its bytes
    // always win over whatever an older firmware may have left lying around.
    bool rescueHeld = false;
    rescueTarget(path);
    if (!fsExists(path) && fsExists(selfOld)) rescueHeld = true;
    fsRemove(selfTmp);
    if (fsExists(path)) fsRemove(selfOld);

    // Phase 2: legacy global names, decided by legacyScratchPlan() -- a pure
    // function so this arm is unit-testable (FFat keeps this file off the native
    // build). Skipped while phase 1 is holding a copy: those bytes are NEWER
    // (this firmware wrote them), so renaming an older legacy scratch onto the
    // target would make the held copy look redundant -- the next save would drop
    // it -- while the car ran the older tuning.
    const char* oldPath = PROFILE_DIR "/~old.json";
    const char* tmpPath = PROFILE_DIR "/~tmp.json";
    switch (legacyScratchPlan(rescueHeld, fsExists(path),
                              fsExists(oldPath), fsExists(tmpPath))) {
        case LEGACY_RESCUE_OLD:
            log_w("[PROF] recovering %s from interrupted write (legacy)", path);
            fsRename(oldPath, path);
            // Did it actually take? FatFs rename failures are rare but the answer
            // decides whether the scratch is still the owner's only complete copy.
            if (!fsExists(path) && fsExists(oldPath)) rescueHeld = true;
            break;
        case LEGACY_RESCUE_TMP:
            // The deployed writer's crash window: those bytes are complete and
            // close()d -- this rescue is what stands between the owner's tuning
            // and the seed.
            log_w("[PROF] recovering %s from interrupted write (legacy tmp)", path);
            fsRename(tmpPath, path);
            if (!fsExists(path) && fsExists(tmpPath)) rescueHeld = true;
            break;
        case LEGACY_NONE:
            break;
    }
    // ONLY once the target is really there -- for BOTH names. An unconditional
    // ~tmp.json remove here was silent data loss: under the deployed writer that
    // file can be the sole complete copy of the owner's tuned profile.
    if (fsExists(path)) { fsRemove(tmpPath); fsRemove(oldPath); }

    if (!fsExists(path)) {
        // Recovery did not take and a scratch (per-target, or either legacy
        // name) is still the owner's only copy. Seeding now would destroy it for
        // good: fsWriteAtomic clears that scratch before it renames. Boot on the
        // built-in table instead and leave the file alone -- the next boot
        // retries the rename.
        if (rescueHeld) {
            log_w("[PROF] recovery of %s failed, keeping the scratch copy, "
                  "using built-in seed", path);
            return;
        }
        // First boot: materialize the built-in profile so there is a file to
        // edit. Only ever the built-in name -- a missing custom profile is not
        // invented, it falls back and says so.
        if (strcmp(_active, PROFILE_DEFAULT_NAME) != 0) {
            log_w("[PROF] '%s' not found, using built-in seed", _active);
            return;
        }
        if (!saveActive()) {
            log_w("[PROF] seed write failed, using built-in seed");
            return;
        }
        // saveActive() reports the file now matches the live table, but only a
        // successful PARSE may claim "fs" -- the load-back below re-asserts it.
        // If the round-trip is ever broken (the codec-asymmetry class of bug)
        // /status stays honest instead of vouching for a parse that failed.
        _fileLoaded = false;
        log_i("[PROF] seeded %s", path);
    }

    // Load it back even when we just wrote it: that proves the write + parse
    // round-trip against the real filesystem rather than assuming it.
    loadFromFile(path);
}

bool Profiles::loadFromFile(const char* path) {
    char*  buf = 0;
    size_t len = 0;
    if (!fsReadAll(path, MAX_JSON, buf, len)) {
        Serial.printf("[PROF] %s unreadable, using built-in seed\n", path);
        return false;
    }

    ProfileMeta m;
    ProfileParseResult r = parseProfile(buf, len, m, _scratch,
                                       ChannelEngine::MAX_CHANNELS);
    free(buf);

    if (!r.ok) {
        // The file stays exactly as it is: it may be the owner's only copy of a
        // tuning session, and it is the evidence for what went wrong. Never
        // auto-repair, never auto-delete.
        Serial.printf("[PROF] %s corrupt, using built-in seed (file kept)\n", path);
        return false;
    }

    // Every channel in the file failed validation. Loading that would leave the
    // engine EMPTY -- decoding nothing at all -- while /status still claimed the
    // profile came from the filesystem. Worse than every other failure path,
    // each of which keeps a working table. Treat it as a corrupt file: the
    // caller's existing table (at boot, the verified built-in seed) stands.
    if (r.nChannels == 0 && r.nSkipped > 0) {
        Serial.printf("[PROF] %s: all %u channels rejected, keeping current table\n",
                      path, (unsigned)r.nSkipped);
        return false;
    }

    // Mutating the engine from an HTTP handler is safe without a lock: handlers
    // run on the Arduino loop task, which is the only task that ever calls
    // channelEngine.process(). A profile switch and a decode can never overlap.
    channelEngine.clear();
    for (uint8_t i = 0; i < r.nChannels; i++) {
        channelEngine.addChannel(_scratch[i]);
    }

    _meta = m;
    strlcpy(_meta.name, _active, sizeof(_meta.name));   // the filename is identity
    channelEngine.setSteerZero(_meta.steerZero);
    _fileLoaded    = true;
    _skippedOnLoad = r.nSkipped;

    Serial.printf("[PROF] %s loaded: %u channels, %u skipped%s\n",
                  _active, (unsigned)r.nChannels, (unsigned)r.nSkipped,
                  r.pidAutoAssigned ? ", pids auto-assigned" : "");
    return true;
}

// -----------------------------------------------------------------------------
// Save
// -----------------------------------------------------------------------------
bool Profiles::writeProfileFile(const char* path, const ProfileMeta& m,
                                const ChannelDef* defs, size_t n) {
    size_t needed = serializeProfile(m, defs, n, 0, 0);
    if (needed == 0 || needed + 1 > MAX_JSON) return false;

    char* buf = (char*)malloc(needed + 1);
    if (!buf) return false;

    // strlen, not the return value: the return is the length the document WANTS,
    // so comparing it to itself would prove nothing. strlen proves the buffer
    // actually got filled.
    serializeProfile(m, defs, n, buf, needed + 1);
    bool ok = (strlen(buf) == needed);
    if (ok) ok = fsWriteAtomic(path, buf, needed);
    free(buf);
    return ok;
}

bool Profiles::saveActive() {
    if (!storageReady()) return false;

    size_t n = channelEngine.channelCount();
    if (n > ChannelEngine::MAX_CHANNELS) n = ChannelEngine::MAX_CHANNELS;
    for (size_t i = 0; i < n; i++) {
        const ChannelDef* d = channelEngine.channel(i);
        if (!d) { n = i; break; }
        _scratch[i] = *d;
    }

    char path[64];
    pathFor(path, sizeof(path), _active);
    if (!writeProfileFile(path, _meta, _scratch, n)) {
        // A failed swap can leave the target MISSING with .~old holding the
        // owner's bytes. _fileLoaded describes a FILE; claiming one that is gone
        // blinds profileSaveNeedsConsent's !fileLoaded arm -- the exact gate that
        // keeps the next edit from deleting the held copy, and the state the page
        // banner is already telling the owner about.
        if (!fsExists(path)) _fileLoaded = false;
        return false;
    }

    // The file IS the live table now, by construction. Recording that is what
    // un-wedges setCanParams(), which refuses to persist while the file is a
    // superset of what is running: without this, a consented take-over left the
    // flags stale until the next reboot and a bitrate change silently reverted
    // -- the exact failure setCanParams' guard exists to prevent. Centralized
    // here so every writer (add, update, delete, reset, seed) gets it.
    _fileLoaded    = true;
    _skippedOnLoad = 0;
    return true;
}

// Point NVS at _active and REMEMBER whether the write took. A silent failure
// means the device boots the previous profile, which the API should be able to
// report rather than the owner discovering it after a reboot.
void Profiles::persistActiveName() {
    _nvsOk = settings.setActiveProfile(_active);
    if (!_nvsOk) Serial.printf("[PROF] WARN: active-profile NVS write failed\n");
}

// -----------------------------------------------------------------------------
// Profile management (I3)
// -----------------------------------------------------------------------------
size_t Profiles::freeBytes() {
    return fsFreeBytes();
}

bool Profiles::profileExists(const char* name) {
    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;
    char path[64];
    pathFor(path, sizeof(path), clean);
    return fsExists(path);
}

// See profiles.h: the file is gone and a scratch is the owner's only complete
// copy. begin() takes that state as a reason to boot on the seed and leave the
// scratch for the next boot's rename retry; every WRITER has to take it as a
// reason to stop and ask, because fsWriteAtomic clears the scratch before it
// renames.
//
// The legacy global scratch is deliberately NOT part of the per-path answer: it
// belongs to whichever profile begin() would rescue it onto (the active one), and
// counting it for every path would let one piece of pre-I2 litter refuse every
// new profile name until the next boot cleaned it up.
//
// So `legacy` is the caller's answer to "is this path the active profile's?", and
// EVERY caller has to answer it honestly -- the firmware deployed right now
// writes the legacy name, so a writer that hardcodes false walks straight over
// the owner's only copy on the one name that matters most. One name is refused,
// the active one, which is the same name a channel edit already 409s on.
//
// BOTH legacy names count, and ~tmp.json is the one that actually occurs: the
// deployed writer only ever produced that name (see begin()'s phase 2). If its
// rescue rename fails, the tmp IS the owner's only complete copy, and a writer
// that could not see it would sail through the consent gate and materialize the
// seed over the name it holds.
bool Profiles::scratchHeldAtPath(const char* path, bool legacy) {
    if (fsExists(path)) return false;       // the real file is there: nothing held

    char scratch[64];
    snprintf(scratch, sizeof(scratch), "%s.~old", path);
    if (fsExists(scratch)) return true;
    return legacy && (fsExists(PROFILE_DIR "/~old.json")
                   || fsExists(PROFILE_DIR "/~tmp.json"));
}

bool Profiles::scratchHeld() const {
    if (!storageReady()) return false;
    char path[64];
    pathFor(path, sizeof(path), _active);
    return scratchHeldAtPath(path, true);
}

bool Profiles::profileScratchHeld(const char* name) {
    if (!storageReady()) return false;
    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;
    char path[64];
    pathFor(path, sizeof(path), clean);
    return scratchHeldAtPath(path, strcmp(clean, _active) == 0);
}

size_t Profiles::listProfiles(ProfileEntry* out, size_t maxOut) {
    if (!out || maxOut == 0 || !storageReady()) return 0;

    size_t n = fsList(PROFILE_DIR, out, maxOut);

    // This FAT driver has been observed returning zero entries for a directory
    // whose files demonstrably exist (see CAMPAIGN: /api/fs/list on root). The
    // selector must never show an empty list while a profile is loaded from
    // that very directory, so fall back to what we KNOW is there.
    char path[64];
    pathFor(path, sizeof(path), _active);
    if (fsExists(path)) {
        bool listed = false;
        for (size_t i = 0; i < n; i++) {
            if (strcmp(out[i].name, _active) == 0) { listed = true; break; }
        }
        if (!listed && n < maxOut) {
            strlcpy(out[n].name, _active, sizeof(out[n].name));
            out[n].bytes = 0;               // unknown; the listing lied about it
            n++;
        }
    }
    return n;
}

bool Profiles::readProfile(const char* name, char*& buf, size_t& len) {
    buf = 0;
    len = 0;
    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;
    char path[64];
    pathFor(path, sizeof(path), clean);
    return fsReadAll(path, MAX_JSON, buf, len);
}

bool Profiles::writeProfileBytes(const char* name, const char* buf, size_t len) {
    if (!storageReady() || !buf || len == 0 || len > MAX_JSON) return false;
    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;
    char path[64];
    pathFor(path, sizeof(path), clean);
    // Replacing the ACTIVE profile's bytes desynchronizes the file from the parse
    // state: only activate()'s successful re-parse may claim it again. Without
    // this, an import whose follow-up activate() fails leaves _fileLoaded
    // describing the PREVIOUS content -- and the next channel edit sails through
    // the consent gate and overwrites the fresh import with it. The clear is
    // SUCCESS-GATED, because the state it describes only exists if the write took.
    bool ok = fsWriteAtomic(path, buf, len);
    // On success the bytes changed and only activate()'s re-parse may claim them.
    // On failure with the target intact, the old file is still on disk and still
    // what the engine runs, so it keeps its claim -- clearing there would make
    // /status say "builtin", raise the false unparsed banner, 409 every edit and
    // stop setCanParams persisting: the bitrate-silently-reverts failure this
    // flag exists to prevent. The one failure that MUST clear it is a swap that
    // left no file at all -- same honesty rule as saveActive(): _fileLoaded
    // describes a FILE, and claiming one that is gone blinds
    // profileSaveNeedsConsent's !fileLoaded arm.
    if (strcmp(clean, _active) == 0 && (ok || !fsExists(path))) _fileLoaded = false;
    // The skip count describes a parse we have just disowned. Leaving it set was
    // harmless for the consent gate (which blocks on !fileLoaded && exists
    // anyway) but it kept /api/channels reporting unparsed channels for a file
    // that is no longer the one on disk, and it is the flag the listen-only
    // converge refuses to write over.
    if (!_fileLoaded) _skippedOnLoad = 0;
    return ok;
}

bool Profiles::serializeActive(char*& buf, size_t& len) {
    buf = 0;
    len = 0;

    size_t n = channelEngine.channelCount();
    if (n > ChannelEngine::MAX_CHANNELS) n = ChannelEngine::MAX_CHANNELS;
    for (size_t i = 0; i < n; i++) {
        const ChannelDef* d = channelEngine.channel(i);
        if (!d) { n = i; break; }
        _scratch[i] = *d;
    }

    size_t needed = serializeProfile(_meta, _scratch, n, 0, 0);
    if (needed == 0 || needed + 1 > MAX_JSON) return false;

    char* p = (char*)malloc(needed + 1);
    if (!p) return false;
    serializeProfile(_meta, _scratch, n, p, needed + 1);
    if (strlen(p) != needed) { free(p); return false; }

    buf = p;
    len = needed;
    return true;
}

ProfileParseResult Profiles::validate(const char* buf, size_t len, ProfileMeta* mOut) {
    ProfileMeta m;
    ProfileParseResult r = parseProfile(buf, len, m, _scratch,
                                        ChannelEngine::MAX_CHANNELS);
    // Additive out-param: the import/activate consent gate has to know what CAN
    // params the document would apply BEFORE anything is written. On !ok the
    // parser has already filled m with the documented defaults, so the caller
    // never reads uninitialized meta.
    if (mOut) *mOut = m;
    return r;
}

// Push the active profile's CAN params onto the driver, reopening the channel
// only when something actually changed -- a needless reopen drops frames for
// the ~1 s the adapter takes to come back.
//
// This is the ONLY path by which profile state reaches the adapter (boot and
// every runtime door), so the listen-only clamp lives HERE and no door can
// forget it: door-by-door gating only ever gets wider (rename and duplicate
// apply nothing now but are live at the next boot; the activate door's
// read-failure skip is falsified by rescueTarget() materializing a file it never
// saw). allowNormal is the caller's consent for the one dangerous direction --
// see effectiveListenOnly().
//
// The clamp is RAM-only, and RAM does not survive a downgrade: an older firmware
// applies the file's listenOnly unconditionally, so a file still saying
// listenOnly:false is a bus-ACK waiting for the next automatic rollback. So the
// clamp firing here ARMS a converge write, which task() performs -- not this
// function, which boot calls from setup() where nothing may write.
void Profiles::applyCanParams(bool allowNormal) {
    BitratePreset p  = bitratePreset();
    bool          lo = effectiveListenOnly(_meta.listenOnly, usb8dev.isListenOnly(),
                                           allowNormal);
    if (lo != _meta.listenOnly) {
        log_w("[PROF] %s requests normal mode - CLAMPED to listen-only "
              "(no consent; use /api/can or allowNormal=1)", _active);
    }
    if (listenOnlyConvergeNeeded(_fileLoaded, _skippedOnLoad, _meta.listenOnly, lo)
        && !_convergePending) {
        _convergePending = true;
        _convergeTries   = 0;
        _convergeLastMs  = 0;
    }
    if (p == usb8dev.getBitratePreset() && lo == usb8dev.isListenOnly()) {
        return;
    }
    usb8dev.setCanParams(p, lo);
    usb8dev.requestReopen();
}

// -----------------------------------------------------------------------------
// Loop-task work
// -----------------------------------------------------------------------------
// ⛔ Write the clamp back into the profile FILE, so a rollback to a firmware
// without the clamp cannot boot the car's bus into normal mode off a file this
// firmware refused to honour. Deliberately here rather than in applyCanParams:
// that runs from setup(), and the boot path writes nothing.
//
// On failure _meta.listenOnly is put BACK to the file's value, because
// /api/channels' profileListenOnly is what the flash tooling's pre-check reads
// to decide whether a rollback would be safe -- a lie there is worse than an
// unconverged file, which the pre-check can still refuse.
void Profiles::task() {
    if (!_convergePending) return;
    if (!storageReady()) return;

    uint32_t now = millis();
    if (_convergeLastMs != 0 && now - _convergeLastMs < CONVERGE_RETRY_MS) return;
    _convergeLastMs = now ? now : 1;

    if (_convergeTries >= CONVERGE_MAX_TRIES) {
        _convergePending = false;
        log_w("[PROF] listen-only converge gave up after %u attempts -- the file "
              "still requests normal mode; the RAM clamp holds",
              (unsigned)_convergeTries);
        return;
    }
    _convergeTries++;

    _meta.listenOnly = true;
    // ACCEPTED TRADE: this goes through the standard writer, so it re-serializes
    // the live table and drops unknown keys the codec would otherwise preserve --
    // exactly as setCanParams documents. It only ever fires on a file that asked
    // for normal mode without consent, and byte-surgery on a document we are
    // writing for SAFETY reasons is new parsing risk in the worst place for it.
    if (saveActive()) {
        _convergePending = false;
        log_i("[PROF] %s converged to listenOnly:true (the clamp is now in the file)",
              _active);
        return;
    }
    _meta.listenOnly = false;
    log_w("[PROF] listen-only converge write failed (attempt %u)",
          (unsigned)_convergeTries);
}

bool Profiles::activate(const char* name, bool allowNormal) {
    if (!storageReady()) return false;

    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;

    char path[64];
    pathFor(path, sizeof(path), clean);

    // An interrupted write to a NON-active profile is only ever noticed here:
    // boot rescues the active one, and this is the moment that one stops being
    // a bystander. Cheap, bounded, and a no-op in the normal case.
    rescueTarget(path);

    if (!fsExists(path)) {
        // Only the built-in name may be activated without a file -- it has a
        // compiled-in table behind it. A missing custom profile is a 404, never
        // an invented empty one.
        if (strcmp(clean, PROFILE_DEFAULT_NAME) != 0) return false;

        // rescueTarget() above just retried the interrupted-write rename and it
        // did not take, so a scratch is still this profile's only complete copy.
        // Materializing the seed would hand that scratch to fsWriteAtomic, which
        // removes it before renaming -- the owner's tuning, gone silently, which
        // is exactly what the channel-edit guard refuses. Refuse here too: a
        // reboot retries the rename, and import&force=1 is the deliberate
        // replacement path.
        if (scratchHeldAtPath(path, strcmp(clean, _active) == 0)) {
            log_w("[PROF] activate %s refused: a recovered copy is held", path);
            return false;
        }

        channelEngine.seedMazdaNd2();
        _meta = nd2SeedMeta();
        strlcpy(_meta.name, clean, sizeof(_meta.name));
        channelEngine.setSteerZero(_meta.steerZero);
        // Adopt the params that are LIVE right now instead of the seed's
        // 500k/listen-only, mirroring begin()'s NVS adoption: materializing the
        // built-in profile must not quietly undo the owner's /can settings.
        uint32_t kbps = bitratePresetToKbps(usb8dev.getBitratePreset());
        _meta.canBitrateKbps = (kbps > 0 && kbps <= 65535) ? (uint16_t)kbps : 500;
        _meta.listenOnly     = usb8dev.isListenOnly();

        strlcpy(_active, clean, sizeof(_active));
        _fileLoaded    = false;
        _skippedOnLoad = 0;

        // Materialize it, then load it back -- the same write+parse proof that
        // first boot does, rather than assuming the round-trip works. Same
        // honesty reset as begin(): only a successful parse may claim "fs".
        if (saveActive()) {
            _fileLoaded = false;
            loadFromFile(path);
        }
        // ⛔ THE POINTER MOVES LAST here too: a cut before it leaves NVS naming
        // the previous profile, which still has its own intact copy to boot.
        persistActiveName();
        return true;
    }

    // Point identity at the candidate BEFORE loading, because loadFromFile
    // stamps _meta.name from _active (the filename is identity). That is safe
    // because loadFromFile is all-or-nothing: on unreadable, corrupt, or
    // all-channels-rejected input it returns false having touched neither the
    // engine nor _meta, so rewinding these three fields fully undoes the
    // attempt and the owner keeps decoding on the profile they had.
    char    prevActive[sizeof(_active)];
    bool    prevLoaded  = _fileLoaded;
    uint8_t prevSkipped = _skippedOnLoad;
    strlcpy(prevActive, _active, sizeof(prevActive));

    strlcpy(_active, clean, sizeof(_active));
    if (!loadFromFile(path)) {
        strlcpy(_active, prevActive, sizeof(_active));
        _fileLoaded    = prevLoaded;
        _skippedOnLoad = prevSkipped;
        return false;
    }

    applyCanParams(allowNormal);
    // ⛔ THE POINTER MOVES LAST: a power cut before it leaves NVS naming the OLD
    // profile, which still has its own intact file to boot.
    persistActiveName();
    return true;
}

void Profiles::setSteerZeroOn(bool on) {
    memset(&_meta.steerZero, 0, sizeof(_meta.steerZero));
    _meta.steerZero.off = !on;
    channelEngine.setSteerZero(_meta.steerZero);
}

bool Profiles::createProfile(const char* name) {
    if (!storageReady()) return false;

    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;

    char path[64];
    pathFor(path, sizeof(path), clean);
    // Never overwrite -- and a held scratch is an existing profile that simply
    // has not been renamed back into place yet (see scratchHeld()). Re-creating
    // the ACTIVE name is the trap: its file is missing, so the name looks free in
    // the selector, and the legacy scratch holding it is exactly what begin()
    // would rescue onto it.
    if (fsExists(path) || scratchHeldAtPath(path, strcmp(clean, _active) == 0)) return false;

    // A new profile starts from the verified built-in table (the only channel
    // set this firmware can vouch for) with the CAN params currently in force.
    size_t n = nd2SeedCount();
    if (n > ChannelEngine::MAX_CHANNELS) n = ChannelEngine::MAX_CHANNELS;
    for (size_t i = 0; i < n; i++) _scratch[i] = nd2SeedChannel(i);

    ProfileMeta m = _meta;
    strlcpy(m.name, clean, sizeof(m.name));
    m.steerZero = nd2SeedMeta().steerZero;   // it IS the seed table
    return writeProfileFile(path, m, _scratch, n);
}

bool Profiles::duplicateProfile(const char* from, const char* to) {
    if (!storageReady()) return false;

    char src[sizeof(_active)], dst[sizeof(_active)];
    if (!sanitizeProfileName(src, sizeof(src), from)) return false;
    if (!sanitizeProfileName(dst, sizeof(dst), to))   return false;
    if (strcmp(src, dst) == 0) return false;

    char srcPath[64], dstPath[64];
    pathFor(srcPath, sizeof(srcPath), src);
    pathFor(dstPath, sizeof(dstPath), dst);
    // A held scratch at the destination is an existing profile that has not been
    // renamed back into place yet: landing on it would strand those bytes for the
    // next boot to delete. Treated as "target exists", like every other writer --
    // including when the destination is the ACTIVE name, whose copy may be parked
    // under the legacy scratch this firmware's predecessor writes.
    if (!fsExists(srcPath) || fsExists(dstPath)
        || scratchHeldAtPath(dstPath, strcmp(dst, _active) == 0)) return false;

    // Byte copy rather than parse+re-serialize: unknown keys and hand-written
    // formatting are the owner's, and the codec promises to preserve them.
    char*  buf = 0;
    size_t len = 0;
    if (!fsReadAll(srcPath, MAX_JSON, buf, len)) return false;
    bool ok = fsWriteAtomic(dstPath, buf, len);
    free(buf);
    return ok;
}

bool Profiles::renameProfile(const char* from, const char* to) {
    if (!storageReady()) return false;

    char src[sizeof(_active)], dst[sizeof(_active)];
    if (!sanitizeProfileName(src, sizeof(src), from)) return false;
    if (!sanitizeProfileName(dst, sizeof(dst), to))   return false;
    if (strcmp(src, dst) == 0) return false;

    char srcPath[64], dstPath[64];
    pathFor(srcPath, sizeof(srcPath), src);
    pathFor(dstPath, sizeof(dstPath), dst);
    // A held scratch at the destination is an existing profile that has not been
    // renamed back into place yet: landing on it would strand those bytes for the
    // next boot to delete. Treated as "target exists", like every other writer --
    // including when the destination is the ACTIVE name, whose copy may be parked
    // under the legacy scratch this firmware's predecessor writes.
    if (!fsExists(srcPath) || fsExists(dstPath)
        || scratchHeldAtPath(dstPath, strcmp(dst, _active) == 0)) return false;

    if (!fsRename(srcPath, dstPath)) return false;

    // The source name no longer has a file, so its scratch must go too: if that
    // name is later re-created, a leftover src.~old would be rescued straight
    // over the new profile.
    dropScratch(srcPath);

    // Follow the pointer only after the file actually moved, so a failed rename
    // can never leave NVS naming a profile that is not there.
    if (strcmp(src, _active) == 0) {
        strlcpy(_active, dst, sizeof(_active));
        strlcpy(_meta.name, dst, sizeof(_meta.name));
        persistActiveName();
    }
    return true;
}

bool Profiles::deleteProfile(const char* name) {
    if (!storageReady()) return false;

    char clean[sizeof(_active)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;
    // Deleting what the engine is running would leave the device pointing at a
    // profile that no longer exists; the owner activates another one first.
    if (strcmp(clean, _active) == 0) return false;

    char path[64];
    pathFor(path, sizeof(path), clean);
    if (!fsExists(path)) return false;
    if (!fsRemove(path)) return false;
    // A deleted profile must not be resurrectable by a later rescue.
    dropScratch(path);
    return true;
}

// -----------------------------------------------------------------------------
// CAN parameters
// -----------------------------------------------------------------------------
BitratePreset Profiles::bitratePreset() const {
    switch (_meta.canBitrateKbps) {
        case 125:  return BITRATE_125K;
        case 250:  return BITRATE_250K;
        case 500:  return BITRATE_500K;
        case 800:  return BITRATE_800K;
        case 1000: return BITRATE_1000K;
        default:   return BITRATE_500K;   // unknown value in a hand-edited file
    }
}

void Profiles::setCanParams(BitratePreset preset, bool listenOnly) {
    uint32_t kbps = bitratePresetToKbps(preset);
    _meta.canBitrateKbps = (kbps > 0 && kbps <= 65535) ? (uint16_t)kbps : 500;
    _meta.listenOnly     = listenOnly;

    // Persist only when the live table is the WHOLE file. With channels that
    // failed validation, saveActive() re-serializes the sanitized table and
    // would silently drop the owner's rejected channel plus every unknown key
    // the codec promises to preserve -- an incidental /api/can POST must not
    // destroy tuning data. The cost is that a reboot re-reads the file's older
    // bitrate; the Channels page surfaces the condition and offers an explicit
    // take-over, which is the only way this should ever resolve.
    if (_fileLoaded && _skippedOnLoad == 0) {
        saveActive();
    } else if (_fileLoaded) {
        Serial.printf("[PROF] CAN params kept in RAM only: %s has %u unparsed channels\n",
                      _active, (unsigned)_skippedOnLoad);
    }
}
