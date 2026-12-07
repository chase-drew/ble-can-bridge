#ifndef PROFILE_SEED_H
#define PROFILE_SEED_H

#include <stddef.h>
#include "channel_engine.h"
#include "profile_codec.h"

// =============================================================================
// Built-in mazda_nd2 seed profile
// =============================================================================
// The verified ND2 channel table, compiled in. It is a SEED, not a lock:
// profiles/UI edits override it at runtime, and every seeded channel keeps a
// "reset to verified default" path back to these values (CAMPAIGN decision 8),
// which is why the table stays in the firmware even once profile files exist.
//
// Also the universal fallback: any profile that is missing, corrupt, or
// unreadable lands the engine back on exactly this table.
//
// Pure C++ (no Arduino headers) so it unit-tests natively alongside the engine.
// =============================================================================

// Number of channels in the built-in seed (12).
size_t nd2SeedCount();

// Seed channel i, outPid pre-assigned to CHANNEL_PID_BASE + i.
// i out of range -> a zeroed def (which validDef rejects).
ChannelDef nd2SeedChannel(size_t i);

// Index of the seed row whose name matches exactly (case-sensitive), or -1.
// This is the ONLY link between a live channel and its verified default: it is
// name-based on purpose, so no extra key has to enter the profile JSON schema
// (additive-frozen). Renaming a channel therefore drops its "reset" affordance,
// which is the honest answer -- a renamed channel is no longer that channel.
int nd2SeedIndexForName(const char* name);

// {"mazda_nd2", 500 kbps, listen-only}.
ProfileMeta nd2SeedMeta();

// Filename stem / NVS default for the built-in profile.
#define PROFILE_DEFAULT_NAME "mazda_nd2"

#endif // PROFILE_SEED_H
