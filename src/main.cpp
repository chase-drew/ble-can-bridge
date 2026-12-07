#include <Arduino.h>
#include "config.h"
#include "usb8dev.h"
#include "can_filter.h"
#include "channel_engine.h"
#include "profiles.h"
#include "ble_racechrono.h"
#include "web_server.h"
#include "settings.h"
#include "wifi_manager.h"
#include "usb_net.h"

#if WIFI_ENABLED
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#endif

// =============================================================================
// Miata CAN-to-BLE Bridge for RaceChrono
// =============================================================================
// Hardware: Arduino Nano ESP32 + 8devices KORLAN USB2CAN
//
// Data flow:
// [CAN Bus] -> [KORLAN USB2CAN] -> [usb_8dev protocol] -> [ESP32] -> [BLE] -> [RaceChrono]
//
// Whitelisted raw frames + decoded profile channels go to BLE.
//
// Debug:
// - WiFi: Connect to same network, open http://<IP>
// - BLE: Connect with nRF Connect, read service 0xFF00
// =============================================================================

// LED pin for status indication (Nano ESP32 has RGB LED on GPIO48)
#define LED_PIN LED_BUILTIN

// Components
CANFilter canFilter;
BLERaceChrono bleRaceChrono;

// State
uint32_t lastStatusUpdate = 0;
uint32_t lastLedToggle = 0;
uint32_t frameCount = 0;
bool ledState = false;
uint32_t usbNetCheckAt = 0;   // millis() of the one-shot USB-network check; 0 = none pending

// Unique CAN IDs seen (the /ids page)
static const size_t MAX_UNIQUE_IDS = 256;
uint32_t uniqueIds[MAX_UNIQUE_IDS];
size_t uniqueIdCount = 0;

// -----------------------------------------------------------------------------
// Track unique CAN IDs
// -----------------------------------------------------------------------------
bool trackUniqueId(uint32_t id) {
    for (size_t i = 0; i < uniqueIdCount; i++) {
        if (uniqueIds[i] == id) {
            return false;
        }
    }

    if (uniqueIdCount < MAX_UNIQUE_IDS) {
        uniqueIds[uniqueIdCount++] = id;
        return true;
    }

    return false;
}

// -----------------------------------------------------------------------------
// Drain received CAN frames from the USB2CAN adapter
// -----------------------------------------------------------------------------
void processCanFrames() {
    CANFrame frame;
    while (usb8dev.receiveFrame(frame)) {
        frameCount++;
        trackUniqueId(frame.id);

        if (canFilter.shouldForward(frame)) {
            bleRaceChrono.sendFrame(frame);
        }

        // On-device decode -> synthetic RC channels (from the active profile).
        // The synthetic frames are not tracked as unique ids and not filtered
        // by canFilter -- RaceChrono's own per-PID filter governs delivery.
        //
        // process() runs UNCONDITIONALLY: the /channels live preview reads the
        // per-channel last value it stores, and that has to work on the bench
        // with no BLE client attached. Only the notify calls are skipped when
        // nobody is listening -- each one costs a String copy plus an os_mbuf
        // allocation, multiplied by the channel count, for a frame that would
        // be dropped inside sendFrame() anyway.
        static ChannelEngine::Out synth[ChannelEngine::MAX_CHANNELS];
        size_t nSynth = channelEngine.process(frame.id, frame.data, frame.dlc,
                                              synth, ChannelEngine::MAX_CHANNELS,
                                              millis());
        if (bleRaceChrono.isConnected()) {
            for (size_t i = 0; i < nSynth; i++) {
                CANFrame sf;
                sf.id        = synth[i].pid;
                sf.dlc       = synth[i].dlc;
                memcpy(sf.data, synth[i].data, sizeof(sf.data));
                sf.extended  = true;
                sf.rtr       = false;
                sf.timestamp = frame.timestamp;
                sf.valid     = true;
                bleRaceChrono.sendFrame(sf);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// Update status displays
// -----------------------------------------------------------------------------
void updateStatus() {
    char status[64];

    if (usb8dev.isOpened()) {
        snprintf(status, sizeof(status), "Frames:%lu IDs:%d BLE:%s",
                 frameCount,
                 (int)uniqueIdCount,
                 bleRaceChrono.isConnected() ? "Y" : "N");
    } else if (usb8dev.isConnected()) {
        snprintf(status, sizeof(status), "USB:Opening BLE:%s",
                 bleRaceChrono.isConnected() ? "Connected" : "Advertising");
    } else {
        snprintf(status, sizeof(status), "USB:Waiting BLE:%s",
                 bleRaceChrono.isConnected() ? "Connected" : "Advertising");
    }

    bleRaceChrono.updateDebugStatus(status);

    // Update web server status
    #if WIFI_ENABLED
    webServer.updateStatus(
        usb8dev.isConnected(),
        bleRaceChrono.isConnected(),
        frameCount,
        uniqueIdCount,
        uniqueIds
    );
    #endif
}

// -----------------------------------------------------------------------------
// LED status indicator
// -----------------------------------------------------------------------------
void updateLed() {
    uint32_t now = millis();
    uint32_t interval;

    if (usb8dev.isOpened() && frameCount > 0) {
        // Fast blink when receiving data
        interval = 100;
    } else if (usb8dev.isConnected()) {
        // Medium blink when USB connected but no data
        interval = 500;
    } else {
        // Slow blink waiting for USB
        interval = 1000;
    }

    if (now - lastLedToggle >= interval) {
        lastLedToggle = now;
        ledState = !ledState;
        digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }
}

#if WIFI_ENABLED
// OTA runs only if an OTA password was in NVS at boot (set on /wifi; a change
// applies after reboot). Latched at boot: a password set later must not start
// ArduinoOTA with the empty password it was configured with. Without OTA, mDNS
// is started directly because ArduinoOTA.begin() is what normally brings it up.
static bool otaEnabled = false;

static void netServicesStart() {
    if (otaEnabled) ArduinoOTA.begin();
    else MDNS.begin(OTA_HOSTNAME);
    MDNS.addService("http", "tcp", 80);
}

static void netServicesStop() {
    if (otaEnabled) ArduinoOTA.end();   // also stops mDNS
    else MDNS.end();
}
#endif

// -----------------------------------------------------------------------------
// Setup
// -----------------------------------------------------------------------------
void setup() {
    // Initialize LED
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);  // LED on during init

    // Initialize BLE first (so we can see status)
    bleRaceChrono.begin();
    bleRaceChrono.updateDebugStatus("Initializing...");

    // Load persisted settings (seeds from config.h on first boot).
    settings.begin();

    // Apply persisted CAN configuration to the filter and the driver.
    canFilter.clearWhitelist();
    for (size_t i = 0; i < settings.whitelistCount(); i++) {
        canFilter.addToWhitelist(settings.whitelistId(i));
    }
    usb8dev.setCanParams(settings.canBitrate(), settings.canListenOnly());

    // Mount FFat and load the active profile into the decode engine (no
    // external hardware; a bounded read + one bounded parse, no retries). Any
    // failure leaves the verified built-in ND2 seed in place, so this cannot
    // stop the boot. Profile CAN params win over the legacy NVS group only when
    // a file actually loaded.
    profiles.begin();
    // Profile CAN params reach the adapter ONLY through the listen-only choke
    // point: the file may tighten to listen-only but may not leave it unless NVS
    // (the owner's /api/can consent record, applied just above) already left it.
    // Boot carries no per-request consent, so a hostile or hand-copied
    // listenOnly:false file -- arriving by rename, duplicate, rescue or import
    // -- boots CLAMPED. Getters, comparisons and two member writes: no
    // loops, waits, blocking I/O or recursion on the boot path. (The clamp's
    // diagnostic goes through Print::printf, which mallocs above 64 chars and
    // returns 0 if that fails -- bounded and non-fatal, but not allocation-free.)
    if (profiles.fileLoaded()) profiles.applyCanParams(false);

    // Initialize WiFi (STA priority list, SoftAP fallback) and web server
    #if WIFI_ENABLED
    bleRaceChrono.updateDebugStatus("Connecting WiFi...");
    wifiManager.begin();
    webServer.begin();

    String ipMsg = (wifiManager.isAPMode() ? "AP: " : "WiFi: ") + wifiManager.ipAddress();
    bleRaceChrono.updateDebugStatus(ipMsg.c_str());

    // Network flashing + mDNS (http://miata-can-bridge.local in STA mode)
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(settings.otaPassword());
    otaEnabled = settings.otaPasswordSet();
    if (!otaEnabled) Serial.println("[OTA] disabled: no OTA password set (see /wifi)");
    // KORLAN USB traffic breaks OTA uploads mid-transfer (6/6 failed attached,
    // first try clean detached), so stop the USB host once auth has passed.
    // A failed upload then restarts to bring CAN back; an auth failure never
    // reaches onStart, so bad passwords can't reboot the bridge.
    static bool usbStoppedForOta = false;
    ArduinoOTA.onStart([]() {
        usbStoppedForOta = usb8dev.deviceCount() >= 0;
        if (usbStoppedForOta) usb8dev.end();
    });
    ArduinoOTA.onError([](ota_error_t) {
        if (usbStoppedForOta) ESP.restart();
    });
    netServicesStart();
    #endif

    // Initialize USB Host
    bleRaceChrono.updateDebugStatus("Init USB Host...");
    if (usb8dev.begin()) {
        bleRaceChrono.updateDebugStatus("USB Ready - Connect KORLAN");
        usbNetCheckAt = millis() + USBNET_WAIT_MS;
    } else {
        bleRaceChrono.updateDebugStatus("USB Init Failed!");
    }

    digitalWrite(LED_PIN, LOW);  // LED off, blinking starts
}

// -----------------------------------------------------------------------------
// Main loop
// -----------------------------------------------------------------------------
void loop() {
    // Nothing at all on the USB port (not even a hub) after USBNET_WAIT_MS:
    // the Nano is plugged into a computer, so hand the port to device mode and
    // serve the web UI over USB networking.
    // ponytail: switch only at boot; reboot (/reboot or power-cycle) to return
    // to bridge mode. A KORLAN plugged in later is not seen until then.
    if (usbNetCheckAt && millis() >= usbNetCheckAt) {
        usbNetCheckAt = 0;
        if (usb8dev.deviceCount() == 0) {
            bool ok = usb8dev.end() && usbNetBegin();
            Serial.printf("[USBNET] no USB device -> network mode: %s\n",
                          ok ? "http://" USBNET_IP "/" : "FAILED");
        }
    }

    // Drive USB connect/open state machine (also handles runtime CAN reopen)
    usb8dev.task();

    // Process incoming CAN data
    processCanFrames();

    // Radio arbitration: WiFi and BLE share the 2.4 GHz antenna, and WiFi
    // traffic starves BLE connection events (supervision timeouts, seen as
    // RaceChrono connect/drop cycling). Turn WiFi fully off the moment a
    // BLE client connects; bring it back once BLE has been quiet for 10 s.
    #if WIFI_ENABLED
    static uint32_t bleQuietSince = 0;
    if (bleRaceChrono.isConnected()) {
        bleQuietSince = 0;
        if (!wifiManager.isSuspended()) {
            netServicesStop();
            wifiManager.suspend();
        }
    } else if (wifiManager.isSuspended()) {
        if (bleQuietSince == 0) bleQuietSince = millis();
        if (millis() - bleQuietSince > 10000) {
            wifiManager.resume();
            netServicesStart();
        }
    }

    // Handle WiFi state machine, web server requests, and OTA
    if (!wifiManager.isSuspended()) {
        wifiManager.task();
        webServer.handle();
        ArduinoOTA.handle();
    } else if (usbNetActive()) {
        webServer.handle();   // the USB link stays up while WiFi is off for BLE
    }
    #endif

    // Does nothing unless a listen-only converge is armed (see Profiles::task).
    profiles.task();

    // Update LED
    updateLed();

    // Update status periodically
    uint32_t now = millis();
    if (now - lastStatusUpdate > 2000) {
        lastStatusUpdate = now;
        updateStatus();
    }

    delay(1);
}
