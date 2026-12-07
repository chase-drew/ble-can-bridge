#include "ble_racechrono.h"
#include "channel_engine.h"   // CHANNEL_PID_BASE (synthetic-id window)

// =============================================================================
// RaceChrono DIY BLE protocol implementation
// =============================================================================
// GATT layout and packet/command formats follow the reference implementation
// (timurrrr/arduino-RaceChrono). Notify packets carry the PID little-endian;
// filter commands arrive big-endian. The asymmetry is part of the protocol.
// =============================================================================

void BLERaceChrono::ServerCallbacks::onConnect(BLEServer* pServer) {
    parent->deviceConnected = true;
    parent->connectCount++;
    // RaceChrono writes its PID configuration right after connecting;
    // start closed so it only ever receives what it asked for.
    parent->resetFilter();
    #if DEBUG_BLE
    Serial.println("[BLE] Client connected");
    #endif
}

void BLERaceChrono::ServerCallbacks::onDisconnect(BLEServer* pServer) {
    parent->deviceConnected = false;
    parent->disconnectCount++;
    // Deliberately keep the filter state: it is reset on the next connect
    // anyway, and preserving it lets /ble show what the last session
    // requested and received.
    #if DEBUG_BLE
    Serial.println("[BLE] Client disconnected");
    #endif
    // Restart advertising
    pServer->startAdvertising();
}

void BLERaceChrono::PidRequestCallbacks::onWrite(BLECharacteristic* characteristic) {
    String value = characteristic->getValue();
    const uint8_t* data = (const uint8_t*)value.c_str();
    size_t len = value.length();

    parent->writeCount++;
    // Append to the rolling command log (newline-separated hex entries)
    char entry[32];
    size_t off = 0;
    for (size_t i = 0; i < len && off + 3 < sizeof(entry) - 2; i++) {
        off += snprintf(entry + off, sizeof(entry) - off, "%02X ", data[i]);
    }
    if (len == 0) { strcpy(entry, "(empty)"); off = 7; }
    size_t used = strlen(parent->writeLog);
    if (used + off + 2 >= sizeof(parent->writeLog)) {
        parent->writeLog[0] = '\0';  // wrap: clear when full
        used = 0;
    }
    snprintf(parent->writeLog + used, sizeof(parent->writeLog) - used,
             "%s\n", entry);

    if (len < 1) return;

    switch (data[0]) {
        case 0:  // Deny all PIDs
            if (len == 1) {
                parent->applyDenyAll();
            }
            break;

        case 1:  // Allow all PIDs, u16 BE interval
            if (len == 3) {
                parent->applyAllowAll((uint16_t)(data[1] << 8 | data[2]));
            }
            break;

        case 2:  // Allow one PID, u16 BE interval + u32 BE pid
            if (len == 7) {
                uint16_t intervalMs = (uint16_t)(data[1] << 8 | data[2]);
                uint32_t pid = (uint32_t)data[3] << 24 | (uint32_t)data[4] << 16 |
                               (uint32_t)data[5] << 8 | data[6];
                parent->applyAllowPid(pid, intervalMs);
            }
            break;
    }
}

BLERaceChrono::BLERaceChrono()
    : pServer(nullptr)
    , pService(nullptr)
    , pDebugService(nullptr)
    , pCanBusCharacteristic(nullptr)
    , pPidRequestCharacteristic(nullptr)
    , pDebugCharacteristic(nullptr)
    , deviceConnected(false)
    , filterMode(FILTER_DENY_ALL)
    , allowAllIntervalMs(0)
    , pidCount(0)
    , framesSent(0)
    , framesDropped(0)
    , connectCount(0)
    , disconnectCount(0)
    , writeCount(0) {
    writeLog[0] = '\0';
}

void BLERaceChrono::begin(const char* deviceName) {
    // Initialize BLE
    BLEDevice::init(deviceName);

    // Create server
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks(this));

    // Create RaceChrono service (16-bit UUID 0x1ff8)
    pService = pServer->createService(BLEUUID((uint16_t)0x1ff8));

    // CAN data characteristic (0x0001): read + notify
    pCanBusCharacteristic = pService->createCharacteristic(
        BLEUUID((uint16_t)0x0001),
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    pCanBusCharacteristic->addDescriptor(new BLE2902());

    // PID request characteristic (0x0002): write (with or without response)
    pPidRequestCharacteristic = pService->createCharacteristic(
        BLEUUID((uint16_t)0x0002),
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    pPidRequestCharacteristic->setCallbacks(new PidRequestCallbacks(this));

    // Start RaceChrono service
    pService->start();

    // Create Debug service (viewable via BLE scanner apps like nRF Connect)
    pDebugService = pServer->createService(DEBUG_SERVICE_UUID);
    pDebugCharacteristic = pDebugService->createCharacteristic(
        DEBUG_STATUS_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    pDebugCharacteristic->addDescriptor(new BLE2902());
    pDebugCharacteristic->setValue("Miata CAN Bridge - Starting...");
    pDebugService->start();

    // Advertise only the RaceChrono service (the app filters scans on 0x1ff8)
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(BLEUUID((uint16_t)0x1ff8));
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);  // Helps with iPhone connection
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    updateDebugStatus("BLE Ready - Waiting for USB");
}

bool BLERaceChrono::isConnected() {
    return deviceConnected;
}

// -----------------------------------------------------------------------------
// RaceChrono PID filter
// -----------------------------------------------------------------------------
void BLERaceChrono::resetFilter() {
    filterMode = FILTER_DENY_ALL;
    allowAllIntervalMs = 0;
    pidCount = 0;
}

void BLERaceChrono::applyDenyAll() {
    resetFilter();
    #if DEBUG_BLE
    Serial.println("[BLE] Filter: deny all");
    #endif
}

void BLERaceChrono::applyAllowAll(uint16_t intervalMs) {
    filterMode = FILTER_ALLOW_ALL;
    allowAllIntervalMs = intervalMs;
    pidCount = 0;  // per-PID throttle entries rebuild on the fly
    #if DEBUG_BLE
    Serial.printf("[BLE] Filter: allow all @ %u ms\n", intervalMs);
    #endif
}

void BLERaceChrono::applyAllowPid(uint32_t pid, uint16_t intervalMs) {
    if (filterMode != FILTER_LIST) {
        filterMode = FILTER_LIST;
        pidCount = 0;
    }
    findOrAddPid(pid, intervalMs);
    #if DEBUG_BLE
    Serial.printf("[BLE] Filter: allow 0x%lX @ %u ms\n", pid, intervalMs);
    #endif
}

BLERaceChrono::PidEntry* BLERaceChrono::findOrAddPid(uint32_t pid, uint16_t intervalMs) {
    for (size_t i = 0; i < pidCount; i++) {
        if (pids[i].pid == pid) {
            pids[i].intervalMs = intervalMs;
            return &pids[i];
        }
    }
    if (pidCount < MAX_PIDS) {
        pids[pidCount] = { pid, intervalMs, 0, 0 };
        return &pids[pidCount++];
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
// CAN data notifications
// -----------------------------------------------------------------------------
bool BLERaceChrono::sendFrame(const CANFrame& frame) {
    if (!deviceConnected) {
        framesDropped++;
        return false;
    }

    // Apply the filter RaceChrono configured
    PidEntry* entry = nullptr;
    switch (filterMode) {
        case FILTER_DENY_ALL:
            framesDropped++;
            return false;

        case FILTER_ALLOW_ALL:
            entry = findOrAddPid(frame.id, allowAllIntervalMs);
            break;

        case FILTER_LIST:
            for (size_t i = 0; i < pidCount; i++) {
                if (pids[i].pid == frame.id) {
                    entry = &pids[i];
                    break;
                }
            }
            if (!entry) {
                framesDropped++;
                return false;
            }
            break;
    }

    // Per-PID rate limit (entry may be null if the throttle table overflowed
    // in allow-all mode; send unthrottled in that case)
    uint32_t now = millis();
    if (entry) {
        uint32_t iv = entry->intervalMs;
        // Floor the SYNTHETIC channels at 25 ms (40 Hz) when RaceChrono asked
        // for "every frame". Each decoded channel adds a notify per source
        // frame, so "allow all, interval 0" multiplies the whole bus rate by the
        // channel count into the NimBLE mbuf pool -- and pool exhaustion makes
        // NimBLE log_e to the UART, which is blocking I/O on the CAN hot path.
        // 40 Hz is well past what any gauge or lap timer resolves. Real bus PIDs
        // are untouched: raw forwarding behaves exactly as it did for v1.0.0
        // clients.
        if (iv == 0 && ChannelEngine::pidInRange(frame.id)) iv = 25;
        if (iv > 0 && now - entry->lastSentMs < iv) {
            framesDropped++;
            return false;
        }
        entry->lastSentMs = now;
        entry->sentCount++;
    }

    // Packet: [PID (4 bytes little-endian)] [data (up to 8 bytes)]
    uint8_t packet[12];
    uint8_t len = frame.dlc <= 8 ? frame.dlc : 8;

    packet[0] = frame.id & 0xFF;
    packet[1] = (frame.id >> 8) & 0xFF;
    packet[2] = (frame.id >> 16) & 0xFF;
    packet[3] = (frame.id >> 24) & 0xFF;
    memcpy(packet + 4, frame.data, len);

    pCanBusCharacteristic->setValue(packet, 4 + len);
    pCanBusCharacteristic->notify();

    framesSent++;
    return true;
}

String BLERaceChrono::getStatusString() {
    String status = "[BLE] ";
    if (deviceConnected) {
        status += "Connected";
        switch (filterMode) {
            case FILTER_DENY_ALL:  status += " | Filter: deny-all"; break;
            case FILTER_ALLOW_ALL: status += " | Filter: allow-all"; break;
            case FILTER_LIST:
                status += " | Filter: ";
                status += pidCount;
                status += " PIDs";
                break;
        }
    } else {
        status += "Disconnected (advertising)";
    }
    status += " | Sent: ";
    status += framesSent;
    status += " | Dropped: ";
    status += framesDropped;
    status += "\nconnects: ";
    status += connectCount;
    status += " disconnects: ";
    status += disconnectCount;
    status += " filter writes: ";
    status += writeCount;
    status += "\nallowed PIDs (";
    status += pidCount;
    status += "):";
    for (size_t i = 0; i < pidCount; i++) {
        char line[64];
        snprintf(line, sizeof(line), "\n  pid %lu (0x%03lX) interval %ums sent %lu",
                 (unsigned long)pids[i].pid, (unsigned long)pids[i].pid,
                 pids[i].intervalMs, (unsigned long)pids[i].sentCount);
        status += line;
    }
    status += "\nfilter write log:\n";
    status += (writeLog[0] ? writeLog : "(none)\n");
    return status;
}

void BLERaceChrono::updateDebugStatus(const char* status) {
    if (pDebugCharacteristic) {
        pDebugCharacteristic->setValue(status);
        if (deviceConnected) {
            pDebugCharacteristic->notify();
        }
    }
}
