#include "settings.h"
#include "config.h"
#include "profile_codec.h"   // sanitizeProfileName
#include "pw_rules.h"

// Global instance
Settings settings;

// NVS layout
#define NVS_NAMESPACE   "miata"
#define KEY_MAGIC       "magic"     // presence => already provisioned
#define KEY_WIFI_COUNT  "wifiN"
#define KEY_WIFI_BLOB   "wifiBlob"
#define KEY_CAN_BR      "canBr"
#define KEY_CAN_LO      "canLO"
#define KEY_WL_COUNT    "wlN"
#define KEY_WL_BLOB     "wlBlob"
#define KEY_ACT_PROF    "actProf"   // active profile name (absent = built-in)
#define KEY_OTA_PW      "otaPw"     // OTA password (absent = OTA disabled)
#define KEY_AP_PW       "apPw"      // SoftAP password (absent = AP_PASSWORD_DEFAULT)
#define SETTINGS_MAGIC  0x01
// Retired keys, left in NVS untouched for a v1.0.0 rollback -- never reuse:
// "canDisc", "autoCap", "rateCap", "lastSlot".

// -----------------------------------------------------------------------------
// Lifecycle
// -----------------------------------------------------------------------------
void Settings::begin() {
    prefs.begin(NVS_NAMESPACE, false);

    if (prefs.getUChar(KEY_MAGIC, 0) != SETTINGS_MAGIC) {
        seedDefaults();
    } else {
        loadAll();
    }
    loadPasswords();
}

void Settings::loadPasswords() {
    // isKey() first: an absent key stays silent instead of logging NVS errors.
    if (prefs.isKey(KEY_AP_PW)) prefs.getString(KEY_AP_PW, _apPw, sizeof(_apPw));
    if (prefs.isKey(KEY_OTA_PW)) {
        prefs.getString(KEY_OTA_PW, _otaPw, sizeof(_otaPw));
    } else if (OTA_PASSWORD[0] != '\0') {
        // One-time migration: a private build (include/secrets.h) carries the
        // password the device already answers to; keep it working after the
        // switch to NVS. Public builds compile OTA_PASSWORD as "" and skip this.
        strlcpy(_otaPw, OTA_PASSWORD, sizeof(_otaPw));
        prefs.putString(KEY_OTA_PW, _otaPw);
    }
    _apPw[sizeof(_apPw) - 1] = '\0';
    _otaPw[sizeof(_otaPw) - 1] = '\0';
}

const char* Settings::apPassword() const {
    return _apPw[0] ? _apPw : AP_PASSWORD_DEFAULT;
}

bool Settings::apPasswordIsDefault() const {
    return strcmp(apPassword(), AP_PASSWORD_DEFAULT) == 0;
}

bool Settings::setOtaPassword(const char* pw) {
    if (!passwordOk(pw)) return false;
    if (prefs.putString(KEY_OTA_PW, pw) != strlen(pw)) return false;
    strlcpy(_otaPw, pw, sizeof(_otaPw));
    return true;
}

bool Settings::setApPassword(const char* pw) {
    if (!passwordOk(pw)) return false;
    if (prefs.putString(KEY_AP_PW, pw) != strlen(pw)) return false;
    strlcpy(_apPw, pw, sizeof(_apPw));
    return true;
}

void Settings::seedDefaults() {
    // WiFi: single rank-0 network from config.h
    _wifiCount = 0;
    if (strlen(WIFI_SSID) > 0) {
        strlcpy(_wifi[0].ssid, WIFI_SSID, sizeof(_wifi[0].ssid));
        strlcpy(_wifi[0].password, WIFI_PASSWORD, sizeof(_wifi[0].password));
        _wifi[0].rank = 0;
        _wifiCount = 1;
    }

    // CAN: 500k, listen-only from config.h, whitelist from config.h
    _bitrate    = BITRATE_500K;
    _listenOnly = (CAN_LISTEN_ONLY != 0);
    _wlCount    = 0;
    for (size_t i = 0; i < CAN_ID_WHITELIST_SIZE && i < MAX_WHITELIST; i++) {
        _whitelist[_wlCount++] = CAN_ID_WHITELIST[i];
    }

    saveWifi();
    saveCan();
    prefs.putUChar(KEY_MAGIC, SETTINGS_MAGIC);
}

void Settings::loadAll() {
    // WiFi
    _wifiCount = prefs.getUChar(KEY_WIFI_COUNT, 0);
    if (_wifiCount > MAX_WIFI) _wifiCount = MAX_WIFI;
    memset(_wifi, 0, sizeof(_wifi));
    if (_wifiCount > 0) {
        prefs.getBytes(KEY_WIFI_BLOB, _wifi, _wifiCount * sizeof(WifiNetwork));
    }
    // Defend against corrupt strings / ranks
    for (size_t i = 0; i < _wifiCount; i++) {
        _wifi[i].ssid[sizeof(_wifi[i].ssid) - 1] = '\0';
        _wifi[i].password[sizeof(_wifi[i].password) - 1] = '\0';
    }
    normalizeRanks();

    // CAN
    uint8_t br = prefs.getUChar(KEY_CAN_BR, BITRATE_500K);
    _bitrate    = (br < BITRATE_COUNT) ? (BitratePreset)br : BITRATE_500K;
    _listenOnly = prefs.getBool(KEY_CAN_LO, true);

    _wlCount = prefs.getUChar(KEY_WL_COUNT, 0);
    if (_wlCount > MAX_WHITELIST) _wlCount = MAX_WHITELIST;
    memset(_whitelist, 0, sizeof(_whitelist));
    if (_wlCount > 0) {
        prefs.getBytes(KEY_WL_BLOB, _whitelist, _wlCount * sizeof(uint32_t));
    }

    // Active profile (additive key; absent on installs from before I2 -> the
    // compiled-in default). isKey() first so an absent key stays silent
    // instead of logging an NVS error every boot.
    if (prefs.isKey(KEY_ACT_PROF)) {
        char tmp[sizeof(_activeProfile)];
        memset(tmp, 0, sizeof(tmp));
        if (prefs.getString(KEY_ACT_PROF, tmp, sizeof(tmp)) > 0 && tmp[0] != '\0') {
            tmp[sizeof(tmp) - 1] = '\0';
            strlcpy(_activeProfile, tmp, sizeof(_activeProfile));
        }
    }
}

// -----------------------------------------------------------------------------
// WiFi group
// -----------------------------------------------------------------------------
bool Settings::getWifi(size_t index, WifiNetwork& out) const {
    if (index >= _wifiCount) return false;
    out = _wifi[index];
    return true;
}

bool Settings::addWifi(const char* ssid, const char* password) {
    if (!ssid || strlen(ssid) == 0) return false;
    if (_wifiCount >= MAX_WIFI) return false;

    // Reject duplicate SSIDs
    for (size_t i = 0; i < _wifiCount; i++) {
        if (strcmp(_wifi[i].ssid, ssid) == 0) return false;
    }

    WifiNetwork& n = _wifi[_wifiCount];
    memset(&n, 0, sizeof(n));
    strlcpy(n.ssid, ssid, sizeof(n.ssid));
    strlcpy(n.password, password ? password : "", sizeof(n.password));
    n.rank = _wifiCount;   // appended at lowest priority
    _wifiCount++;

    saveWifi();
    return true;
}

bool Settings::deleteWifi(size_t index) {
    if (index >= _wifiCount) return false;
    for (size_t i = index; i + 1 < _wifiCount; i++) {
        _wifi[i] = _wifi[i + 1];
    }
    _wifiCount--;
    normalizeRanks();
    saveWifi();
    return true;
}

bool Settings::moveWifiUp(size_t index) {
    if (index == 0 || index >= _wifiCount) return false;
    WifiNetwork tmp = _wifi[index - 1];
    _wifi[index - 1] = _wifi[index];
    _wifi[index] = tmp;
    normalizeRanks();
    saveWifi();
    return true;
}

bool Settings::moveWifiDown(size_t index) {
    if (index + 1 >= _wifiCount) return false;
    WifiNetwork tmp = _wifi[index + 1];
    _wifi[index + 1] = _wifi[index];
    _wifi[index] = tmp;
    normalizeRanks();
    saveWifi();
    return true;
}

void Settings::normalizeRanks() {
    for (size_t i = 0; i < _wifiCount; i++) {
        _wifi[i].rank = i;
    }
}

void Settings::saveWifi() {
    prefs.putUChar(KEY_WIFI_COUNT, _wifiCount);
    if (_wifiCount > 0) {
        prefs.putBytes(KEY_WIFI_BLOB, _wifi, _wifiCount * sizeof(WifiNetwork));
    } else {
        prefs.remove(KEY_WIFI_BLOB);
    }
}

// -----------------------------------------------------------------------------
// CAN group
// -----------------------------------------------------------------------------
uint32_t Settings::whitelistId(size_t index) const {
    return (index < _wlCount) ? _whitelist[index] : 0;
}

void Settings::setCan(BitratePreset preset, bool listenOnly) {
    _bitrate    = (preset < BITRATE_COUNT) ? preset : BITRATE_500K;
    _listenOnly = listenOnly;
}

void Settings::setWhitelist(const uint32_t* ids, size_t count) {
    if (count > MAX_WHITELIST) count = MAX_WHITELIST;
    _wlCount = 0;
    for (size_t i = 0; i < count && ids; i++) {
        _whitelist[_wlCount++] = ids[i];
    }
}

void Settings::saveCan() {
    prefs.putUChar(KEY_CAN_BR, (uint8_t)_bitrate);
    prefs.putBool(KEY_CAN_LO, _listenOnly);
    prefs.putUChar(KEY_WL_COUNT, _wlCount);
    if (_wlCount > 0) {
        prefs.putBytes(KEY_WL_BLOB, _whitelist, _wlCount * sizeof(uint32_t));
    } else {
        prefs.remove(KEY_WL_BLOB);
    }
}

// -----------------------------------------------------------------------------
// Active profile
// -----------------------------------------------------------------------------
bool Settings::setActiveProfile(const char* name) {
    char clean[sizeof(_activeProfile)];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) return false;  // nothing usable
    strlcpy(_activeProfile, clean, sizeof(_activeProfile));
    // putString answers the byte count it stored; anything short is a failed
    // write, and the caller needs to know because the next boot would then come
    // up on the previous profile.
    return prefs.putString(KEY_ACT_PROF, _activeProfile) == strlen(_activeProfile);
}
