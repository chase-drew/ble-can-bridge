#ifndef BLE_RACECHRONO_H
#define BLE_RACECHRONO_H

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "can_frame.h"
#include "config.h"

// =============================================================================
// RaceChrono BLE Service
// =============================================================================
// Implements the RaceChrono DIY BLE protocol:
//   https://github.com/aollin/racechrono-ble-diy-device
//   https://github.com/timurrrr/arduino-RaceChrono (reference implementation)
//
// Service 0x1ff8 with two characteristics:
//   0x0001 (read/notify): CAN data packets [pid u32 LE][data 0-8 bytes]
//   0x0002 (write): PID filter commands from RaceChrono:
//     [0]                       deny all PIDs
//     [1, ivl_hi, ivl_lo]       allow all PIDs, u16 BE interval ms
//     [2, ivl_hi, ivl_lo, p3..p0] allow one PID, u16 BE interval + u32 BE pid
//
// The filter starts in deny-all on every connection; RaceChrono writes its
// config right after connecting. Honoring per-PID intervals keeps the BLE
// link from being flooded by the full bus rate.
// =============================================================================

// Debug service UUID (readable from BLE scanner apps)
#define DEBUG_SERVICE_UUID        "0000ff00-0000-1000-8000-00805f9b34fb"
#define DEBUG_STATUS_UUID         "0000ff01-0000-1000-8000-00805f9b34fb"

class BLERaceChrono {
public:
    BLERaceChrono();

    // Initialize BLE with device name
    void begin(const char* deviceName = BLE_DEVICE_NAME);

    // Check if a client is connected
    bool isConnected();

    // Send a CAN frame to RaceChrono (applies the RaceChrono PID filter)
    // Returns true if a notification was sent
    bool sendFrame(const CANFrame& frame);

    // Get connection status string for debugging
    String getStatusString();

    // Update debug status (viewable via BLE scanner)
    void updateDebugStatus(const char* status);

    // Get stats
    uint32_t getFramesSent() { return framesSent; }
    uint32_t getFramesDropped() { return framesDropped; }
    size_t getAllowedPidCount() { return pidCount; }
    void resetStats() { framesSent = 0; framesDropped = 0; }

private:
    // RaceChrono PID filter state (rewritten by the app on each connection)
    enum FilterMode { FILTER_DENY_ALL, FILTER_ALLOW_ALL, FILTER_LIST };

    struct PidEntry {
        uint32_t pid;
        uint16_t intervalMs;
        uint32_t lastSentMs;
        uint32_t sentCount;
    };
    static const size_t MAX_PIDS = 128;

    void resetFilter();
    void applyDenyAll();
    void applyAllowAll(uint16_t intervalMs);
    void applyAllowPid(uint32_t pid, uint16_t intervalMs);
    PidEntry* findOrAddPid(uint32_t pid, uint16_t intervalMs);

    BLEServer* pServer;
    BLEService* pService;
    BLEService* pDebugService;
    BLECharacteristic* pCanBusCharacteristic;
    BLECharacteristic* pPidRequestCharacteristic;
    BLECharacteristic* pDebugCharacteristic;

    bool deviceConnected;

    FilterMode filterMode;
    uint16_t allowAllIntervalMs;
    PidEntry pids[MAX_PIDS];
    size_t pidCount;

    uint32_t framesSent;
    uint32_t framesDropped;

    // Connection diagnostics (served at /ble)
    uint32_t connectCount;
    uint32_t disconnectCount;
    uint32_t writeCount;
    char writeLog[512];  // rolling newline-separated hex log of filter writes

    // Server callbacks
    class ServerCallbacks : public BLEServerCallbacks {
    public:
        ServerCallbacks(BLERaceChrono* parent) : parent(parent) {}
        void onConnect(BLEServer* pServer) override;
        void onDisconnect(BLEServer* pServer) override;
    private:
        BLERaceChrono* parent;
    };

    // PID request write handler
    class PidRequestCallbacks : public BLECharacteristicCallbacks {
    public:
        PidRequestCallbacks(BLERaceChrono* parent) : parent(parent) {}
        void onWrite(BLECharacteristic* characteristic) override;
    private:
        BLERaceChrono* parent;
    };

    friend class ServerCallbacks;
    friend class PidRequestCallbacks;
};

#endif // BLE_RACECHRONO_H
