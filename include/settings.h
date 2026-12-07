#ifndef SETTINGS_H
#define SETTINGS_H

#include <Arduino.h>
#include <Preferences.h>
#include "usb8dev.h"   // BitratePreset

// =============================================================================
// Persistent settings (NVS via Preferences)
// =============================================================================
// Two groups are stored in the "miata" NVS namespace:
//   - WiFi networks : up to 8 {ssid, password, rank}, kept sorted by rank
//                     (0 = highest priority)
//   - CAN settings  : bitrate preset, listen-only, whitelist
//
// On first boot (no NVS data) everything is seeded from the compile-time
// defaults in config.h, so an un-provisioned device behaves exactly as before.
// =============================================================================

struct WifiNetwork {
    char    ssid[33];      // 32 chars + NUL
    char    password[65];  // 64 chars + NUL (WPA2 max)
    uint8_t rank;          // 0 = highest priority; kept equal to array index
};

class Settings {
public:
    static const size_t MAX_WIFI = 8;
    static const size_t MAX_WHITELIST = 64;

    // Open NVS; load stored values or seed defaults on first boot.
    void begin();

    // ---- WiFi networks (index is rank order: 0 = highest priority) ----------
    size_t wifiCount() const { return _wifiCount; }
    bool   getWifi(size_t index, WifiNetwork& out) const;
    bool   addWifi(const char* ssid, const char* password);  // append (lowest pri)
    bool   deleteWifi(size_t index);
    bool   moveWifiUp(size_t index);
    bool   moveWifiDown(size_t index);

    // ---- CAN settings -------------------------------------------------------
    BitratePreset canBitrate()   const { return _bitrate; }
    bool          canListenOnly() const { return _listenOnly; }
    size_t        whitelistCount() const { return _wlCount; }
    uint32_t      whitelistId(size_t index) const;

    // Replace the CAN group and persist it.
    void setCan(BitratePreset preset, bool listenOnly);
    void setWhitelist(const uint32_t* ids, size_t count);
    void saveCan();

    // ---- Active profile ------------------------------------------------------
    // Name only (the profile itself is a JSON file — see profiles.h). Additive
    // NVS key: absent means the built-in default, so old NVS boots new firmware
    // and new NVS is invisible to old firmware.
    const char* activeProfile() const { return _activeProfile; }
    // Sanitized, persists immediately. False when the name was unusable or the
    // NVS write did not take -- callers surface that rather than letting the
    // owner discover it at the next boot.
    bool        setActiveProfile(const char* name);

    // ---- Device passwords (write-only: never echoed by any page or JSON) ----
    // Additive NVS keys "otaPw" / "apPw"; absent = OTA off / default hotspot pw.
    const char* otaPassword() const { return _otaPw; }   // "" = OTA disabled
    bool        otaPasswordSet() const { return _otaPw[0] != '\0'; }
    const char* apPassword() const;                     // falls back to default
    bool        apPasswordIsDefault() const;
    // Validated (pw_rules.h) and persisted; false = rejected or NVS write failed.
    bool        setOtaPassword(const char* pw);
    bool        setApPassword(const char* pw);

private:
    Preferences prefs;

    char _otaPw[64] = "";
    char _apPw[64]  = "";
    void loadPasswords();

    WifiNetwork _wifi[MAX_WIFI];
    size_t      _wifiCount = 0;

    BitratePreset _bitrate    = BITRATE_500K;
    bool          _listenOnly = true;
    uint32_t      _whitelist[MAX_WHITELIST];
    size_t        _wlCount    = 0;

    // Active profile name (filename stem, not a path)
    char    _activeProfile[24] = "mazda_nd2";

    void seedDefaults();
    void loadAll();
    void saveWifi();
    void normalizeRanks();
};

extern Settings settings;

#endif // SETTINGS_H
