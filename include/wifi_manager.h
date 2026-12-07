#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>

// =============================================================================
// WiFi priority manager
// =============================================================================
// Owns the WiFi lifecycle for the bridge:
//   - On boot: scan once, try the saved networks (settings) in rank order,
//     ~10 s per network. The initial boot connect is allowed to block.
//   - If none connect: bring up SoftAP "MiataCAN-Bridge" (WPA2, ch 1) so a
//     phone can reach 192.168.4.1 and configure everything.
//   - While the AP is up, retry the scan+connect cycle every 60 s WITHOUT
//     blocking the loop (async scan + polled connect, driven from task()).
// The web server and OTA run in both STA and AP modes.
// =============================================================================

class WifiManager {
public:
    // Blocking initial connect; falls back to SoftAP if nothing connects.
    void begin();

    // Non-blocking state machine (call every loop iteration).
    void task();

    bool    isSTAConnected();
    bool    isAPMode();
    String  currentSSID();
    String  ipAddress();
    int32_t rssi();

    // Ask the manager to re-evaluate saved networks (non-blocking).
    void requestReconnect() { _reconnectRequested = true; }

    // BLE coexistence: WiFi and BLE share the 2.4 GHz radio, and a busy WiFi
    // link starves BLE connection events. suspend() turns WiFi fully off for
    // the duration of a RaceChrono session; resume() re-runs the normal
    // connect flow (blocking, like boot) afterwards.
    void suspend();
    void resume();
    bool isSuspended() { return _suspended; }

private:
    static const uint32_t RETRY_INTERVAL_MS  = 60000;
    static const uint32_t CONNECT_TIMEOUT_MS = 10000;
    static const uint32_t DROP_GRACE_MS      = 15000;

    enum RetryState { R_IDLE, R_SCANNING, R_CONNECTING };

    bool       _apActive = false;
    bool       _suspended = false;
    RetryState _rstate = R_IDLE;
    uint32_t   _lastRetryMs = 0;
    uint32_t   _connectStartMs = 0;
    uint32_t   _disconnectedSince = 0;
    bool       _reconnectRequested = false;
    bool       _forceRetryNow = false;

    // Candidate list for the async retry cycle (settings indices, rank order).
    uint8_t _cand[8];
    size_t  _candCount = 0;
    size_t  _candIdx = 0;

    bool   tryConnectBlocking();
    void   startAP();
    void   stopAP();
    void   runRetryCycle();
    size_t buildCandidates(int scanCount);
    void   beginConnectCandidate(size_t i);
};

extern WifiManager wifiManager;

#endif // WIFI_MANAGER_H
