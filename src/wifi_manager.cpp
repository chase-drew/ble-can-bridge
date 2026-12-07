#include "wifi_manager.h"
#include "settings.h"

// Global instance
WifiManager wifiManager;

#define AP_SSID  "MiataCAN-Bridge"
// Password: settings.apPassword() (NVS, default AP_PASSWORD_DEFAULT in config.h)

// -----------------------------------------------------------------------------
// Boot: blocking connect, then SoftAP fallback
// -----------------------------------------------------------------------------
void WifiManager::begin() {
    WiFi.persistent(false);        // we manage credentials ourselves
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);

    if (tryConnectBlocking()) {
        _apActive = false;
        Serial.print("[WiFi] connected, IP ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("[WiFi] no saved network reachable - starting SoftAP");
        startAP();
    }
}

bool WifiManager::tryConnectBlocking() {
    int n = WiFi.scanNetworks();   // synchronous scan (boot only)
    if (n <= 0) return false;

    for (size_t r = 0; r < settings.wifiCount(); r++) {
        WifiNetwork net;
        if (!settings.getWifi(r, net)) continue;

        bool present = false;
        for (int j = 0; j < n; j++) {
            if (WiFi.SSID(j) == net.ssid) { present = true; break; }
        }
        if (!present) continue;

        Serial.print("[WiFi] connecting to ");
        Serial.println(net.ssid);
        WiFi.begin(net.ssid, net.password);

        uint32_t start = millis();
        while (WiFi.status() != WL_CONNECTED) {
            if (millis() - start > CONNECT_TIMEOUT_MS) break;
            delay(200);
        }
        if (WiFi.status() == WL_CONNECTED) {
            WiFi.setSleep(false);  // modem sleep adds ~1s latency spikes to HTTP/OTA
            WiFi.scanDelete();
            return true;
        }
        WiFi.disconnect();
    }

    WiFi.scanDelete();
    return false;
}

// -----------------------------------------------------------------------------
// SoftAP control
// -----------------------------------------------------------------------------
void WifiManager::startAP() {
    WiFi.mode(WIFI_AP_STA);
    // ponytail: a new password applies the next time the AP starts (reboot or
    // connection loss), so changing it never kicks the phone that set it.
    WiFi.softAP(AP_SSID, settings.apPassword(), 1);   // WPA2, channel 1
    _apActive = true;
    _rstate = R_IDLE;
    _lastRetryMs = millis();            // first async retry after RETRY_INTERVAL
    _candCount = 0;
    _candIdx = 0;
    Serial.print("[WiFi] SoftAP '" AP_SSID "' at ");
    Serial.println(WiFi.softAPIP());
}

void WifiManager::stopAP() {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    _apActive = false;
}

// -----------------------------------------------------------------------------
// Non-blocking state machine (call each loop)
// -----------------------------------------------------------------------------
void WifiManager::suspend() {
    if (_suspended) return;
    _suspended = true;
    if (_apActive) stopAP();
    WiFi.disconnect(true);  // drop STA and power the WiFi radio down
    WiFi.mode(WIFI_OFF);
    _rstate = R_IDLE;
    Serial.println("[WiFi] Suspended (BLE session active)");
}

void WifiManager::resume() {
    if (!_suspended) return;
    _suspended = false;
    Serial.println("[WiFi] Resuming after BLE session");
    // Session is over, so the boot-style blocking connect is acceptable here.
    // CAN frames queued during the reconnect are dropped by the driver's
    // bounded queue; only discovery counters are affected.
    begin();
}

void WifiManager::task() {
    if (_suspended) return;

    if (_reconnectRequested) {
        _reconnectRequested = false;
        WiFi.disconnect();              // drop current STA link so we re-evaluate
        if (!_apActive) startAP();      // stay reachable while re-evaluating
        _rstate = R_IDLE;
        _forceRetryNow = true;
        _disconnectedSince = 0;
    }

    if (WiFi.status() == WL_CONNECTED) {
        _disconnectedSince = 0;
        if (_apActive) {
            stopAP();
            _rstate = R_IDLE;
            Serial.print("[WiFi] connected, IP ");
            Serial.println(WiFi.localIP());
        }
        return;
    }

    // Not connected in STA.
    if (!_apActive) {
        if (_disconnectedSince == 0) _disconnectedSince = millis();
        if (millis() - _disconnectedSince < DROP_GRACE_MS) return;  // let autoreconnect try
        Serial.println("[WiFi] connection lost - starting SoftAP");
        startAP();
    }

    runRetryCycle();
}

void WifiManager::runRetryCycle() {
    uint32_t now = millis();
    switch (_rstate) {
        case R_IDLE:
            if (_forceRetryNow || (now - _lastRetryMs >= RETRY_INTERVAL_MS)) {
                _forceRetryNow = false;
                _lastRetryMs = now;
                if (settings.wifiCount() == 0) break;
                WiFi.scanDelete();
                WiFi.scanNetworks(true);   // async scan
                _rstate = R_SCANNING;
            }
            break;

        case R_SCANNING: {
            int n = WiFi.scanComplete();
            if (n == WIFI_SCAN_RUNNING) break;
            if (n < 0) { WiFi.scanDelete(); _rstate = R_IDLE; break; }
            buildCandidates(n);
            WiFi.scanDelete();
            _candIdx = 0;
            if (_candCount == 0) { _rstate = R_IDLE; break; }
            beginConnectCandidate(0);
            break;
        }

        case R_CONNECTING:
            if (WiFi.status() == WL_CONNECTED) {
                _rstate = R_IDLE;          // task() top will drop the AP
                break;
            }
            if (now - _connectStartMs >= CONNECT_TIMEOUT_MS) {
                _candIdx++;
                if (_candIdx < _candCount) {
                    beginConnectCandidate(_candIdx);
                } else {
                    _rstate = R_IDLE;      // exhausted; wait for next interval
                }
            }
            break;
    }
}

size_t WifiManager::buildCandidates(int scanCount) {
    _candCount = 0;
    size_t wc = settings.wifiCount();
    for (size_t r = 0; r < wc && _candCount < sizeof(_cand); r++) {
        WifiNetwork net;
        if (!settings.getWifi(r, net)) continue;
        for (int j = 0; j < scanCount; j++) {
            if (WiFi.SSID(j) == net.ssid) {
                _cand[_candCount++] = (uint8_t)r;
                break;
            }
        }
    }
    return _candCount;
}

void WifiManager::beginConnectCandidate(size_t i) {
    WifiNetwork net;
    if (!settings.getWifi(_cand[i], net)) { _rstate = R_IDLE; return; }
    Serial.print("[WiFi] retry connect to ");
    Serial.println(net.ssid);
    WiFi.begin(net.ssid, net.password);
    _connectStartMs = millis();
    _rstate = R_CONNECTING;
}

// -----------------------------------------------------------------------------
// Accessors
// -----------------------------------------------------------------------------
bool WifiManager::isSTAConnected() {
    return WiFi.status() == WL_CONNECTED;
}

bool WifiManager::isAPMode() {
    return _apActive && WiFi.status() != WL_CONNECTED;
}

String WifiManager::currentSSID() {
    if (WiFi.status() == WL_CONNECTED) return WiFi.SSID();
    if (_apActive) return String(AP_SSID) + " (AP)";
    return String("");
}

String WifiManager::ipAddress() {
    if (WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
    if (_apActive) return WiFi.softAPIP().toString();
    return String("0.0.0.0");
}

int32_t WifiManager::rssi() {
    return (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
}
