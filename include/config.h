#ifndef CONFIG_H
#define CONFIG_H

// =============================================================================
// Miata CAN-BLE Bridge Configuration
// =============================================================================

// Local secret overrides: gitignored include/secrets.h (template:
// include/secrets.h.example) may re-define the credential macros below.
// Anything it doesn't define falls back to the placeholder defaults here.
#if __has_include("secrets.h")
#include "secrets.h"
#endif

// -----------------------------------------------------------------------------
// CAN Bus Configuration (usb_8dev manual bit timing, 32 MHz adapter clock)
// -----------------------------------------------------------------------------
// Bitrate = 32 MHz / (BRP * (1 + SEG1 + SEG2))
// 500 kbit/s for ND Miata: 32 MHz / (4 * 16), sample point 87.5%
#define CAN_TIMING_SEG1 13  // prop_seg + phase_seg1
#define CAN_TIMING_SEG2 2   // phase_seg2
#define CAN_TIMING_SJW  1
#define CAN_TIMING_BRP  4

// Listen-only mode: adapter never transmits or ACKs, guaranteed passive on
// the car's bus. Set to 0 only if the adapter is the sole other node (bench).
#define CAN_LISTEN_ONLY 1

// -----------------------------------------------------------------------------
// CAN ID Whitelist (raw frames forwarded to BLE)
// -----------------------------------------------------------------------------
// Common Mazda ND Miata IDs:
const uint32_t CAN_ID_WHITELIST[] = {
    0x201,  // RPM, throttle position (suspected)
    0x200,  // Steering angle (suspected)
    0x212,  // Vehicle speed (suspected)
    0x231,  // Brake pressure (suspected)
    0x240,  // Accelerator pedal (suspected)
    0x4B0,  // Wheel speeds (suspected)
};
const size_t CAN_ID_WHITELIST_SIZE = sizeof(CAN_ID_WHITELIST) / sizeof(CAN_ID_WHITELIST[0]);

// -----------------------------------------------------------------------------
// WiFi Configuration (Station Mode)
// -----------------------------------------------------------------------------
#define WIFI_ENABLED 1
// Optional bootstrap network. Leave blank to start the SoftAP config portal on
// first boot and add/rank networks from the web UI (persisted in NVS). Do NOT
// commit real credentials here — put them in include/secrets.h.
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#define WIFI_CONNECT_TIMEOUT_MS 10000

// -----------------------------------------------------------------------------
// OTA (network flashing) Configuration
// -----------------------------------------------------------------------------
// Flash over WiFi: pio run -e nano_esp32_ota -t upload
// Remote reboot:   curl -X POST http://<ip>/reboot
#ifndef OTA_HOSTNAME
#define OTA_HOSTNAME "miata-can-bridge"
#endif
// The OTA password lives in NVS and is set on the /wifi page. Until one is set,
// wireless flashing (ArduinoOTA) stays OFF. Private builds may still define
// OTA_PASSWORD in include/secrets.h: on a device whose NVS has no OTA password
// yet, it is copied into NVS once at boot (migration for older devices).
// Empty here = public build, nothing secret compiled in.
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif

// SoftAP ("hotspot") password until the owner sets one on /wifi (WPA2: 8-63
// chars). The web UI warns while this public default is in use.
#define AP_PASSWORD_DEFAULT "miata-can"

// -----------------------------------------------------------------------------
// Firmware updates from GitHub releases (/update)
// -----------------------------------------------------------------------------
// The release asset URLs are fixed: /update never fetches a user-supplied URL.
#define FW_REPO "chase-drew/ble-can-bridge"
#define FW_RELEASE_URL "https://github.com/" FW_REPO "/releases/latest/download/"
// FW_SHA / FW_DATE are injected by tools/build_id.py (fallback: unknown)
#ifndef FW_SHA
#define FW_SHA "unknown"
#endif
#ifndef FW_DATE
#define FW_DATE "unknown"
#endif

// -----------------------------------------------------------------------------
// BLE Configuration
// -----------------------------------------------------------------------------
#define BLE_DEVICE_NAME "Miata CAN Bridge"

// RaceChrono BLE Service UUIDs
// Note: RaceChrono uses a specific DIY protocol
#define RACECHRONO_SERVICE_UUID        "00001ff8-0000-1000-8000-00805f9b34fb"
#define RACECHRONO_CAN_BUS_UUID        "00001ff9-0000-1000-8000-00805f9b34fb"

// -----------------------------------------------------------------------------
// Debug Configuration
// -----------------------------------------------------------------------------
#define SERIAL_DEBUG 1
#define SERIAL_BAUD 115200

// Print raw SLCAN data (very verbose)
#define DEBUG_SLCAN_RAW 0

// Print parsed CAN frames
#define DEBUG_CAN_FRAMES 1

// Print BLE events
#define DEBUG_BLE 1

// -----------------------------------------------------------------------------
// Timing Configuration
// -----------------------------------------------------------------------------
// How often to process USB data (ms)
#define USB_POLL_INTERVAL_MS 1

// BLE notification interval throttle (ms) - 0 for no throttle
#define BLE_NOTIFY_INTERVAL_MS 0

// Watchdog timeout for KORLAN communication (ms)
#define KORLAN_TIMEOUT_MS 5000

// -----------------------------------------------------------------------------
// USB management network (see usb_net.h)
// -----------------------------------------------------------------------------
// If NO USB device at all (hub included) is on the port this long after the USB
// host starts, the port switches to device mode as a USB network adapter and
// the web UI is served at http://USBNET_IP/ (computer gets .2+ by DHCP, /24).
#define USBNET_WAIT_MS 15000
#define USBNET_IP "192.168.7.1"

#endif // CONFIG_H
