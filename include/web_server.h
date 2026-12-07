#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"

// =============================================================================
// Configuration / Debug web server
// =============================================================================
// Serves the status dashboard and the WiFi / CAN / channels configuration pages.
// The WiFi lifecycle (STA vs SoftAP) is owned by WifiManager; this class only
// sets up routes and processes requests. Runs in both STA and AP modes.
// =============================================================================

class DebugWebServer {
public:
    DebugWebServer();

    // Register routes and start listening (WiFi must already be up).
    bool begin();

    // Process web server requests (call in loop).
    void handle();

    // Update the cached status values pushed from the main loop.
    void updateStatus(
        bool usbConnected,
        bool bleConnected,
        uint32_t frameCount,
        size_t uniqueIdCount,
        uint32_t* uniqueIds
    );

private:
    WebServer server;
    bool rebootPending = false;
    uint32_t rebootRequestedAt = 0;

    // Cached status values (from main loop)
    bool _usbConnected;
    bool _bleConnected;
    uint32_t _frameCount;
    size_t _uniqueIdCount;
    uint32_t* _uniqueIds;

    // Page handlers
    void handleRoot();
    void handleWifiPage();
    void handleCanPage();
    void handleChannelsPage();
    void handleUpdatePage();

    // Firmware update from the official GitHub release (/update)
    void handleApiUpdateCheck();
    void handleApiUpdateInstall();

    // API / action handlers
    void handleStatus();
    void handleIds();
    void handleReboot();
    void handleApiWifiPost();
    void handleApiCanPost();
    void handleNotFound();

    // Channels / profiles API (I3)
    void handleApiChannelsGet();
    void handleApiChannelsPost();
    void handleApiChannelsLive();
    void handleApiProfilesGet();
    void handleApiProfilesPost();
    void handleApiProfileExport();
    void handleApiProfileImport();
    void handleApiDebugInject();
    // True (and already answered 409) when a mutation would silently destroy
    // channels the active profile file holds but the codec could not parse.
    bool channelsWriteBlocked();

    // JSON builders
    String generateStatusJSON();
    String generateIdsJSON();
    String generateWifiJSON();
    String generateCanJSON();
    String generateChannelsJSON();
};

extern DebugWebServer webServer;

#endif // WEB_SERVER_H
