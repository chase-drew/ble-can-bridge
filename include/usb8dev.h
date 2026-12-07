#ifndef USB8DEV_H
#define USB8DEV_H

#include <Arduino.h>
#include "can_frame.h"

// -----------------------------------------------------------------------------
// CAN bitrate presets (32 MHz adapter clock, ~87.5% sample point)
// -----------------------------------------------------------------------------
enum BitratePreset : uint8_t {
    BITRATE_125K = 0,
    BITRATE_250K,
    BITRATE_500K,
    BITRATE_800K,
    BITRATE_1000K,
    BITRATE_COUNT
};

// Nominal bitrate in kbps for a preset (0 if out of range).
uint32_t bitratePresetToKbps(BitratePreset preset);

// Short label for a preset ("500k"), "?" if out of range.
const char* bitratePresetLabel(BitratePreset preset);

// =============================================================================
// USB Host driver for the 8devices USB2CAN (KORLAN) adapter
// =============================================================================
// The KORLAN enumerates as a vendor-specific device (VID 0x0483, PID 0x1234)
// and speaks the binary "usb_8dev" protocol, documented by the Linux kernel
// driver drivers/net/can/usb/usb_8dev.c.
//
// Received CAN frames are parsed in the USB client task and pushed onto a
// FreeRTOS queue; drain the queue from the Arduino loop with receiveFrame().
// =============================================================================

class USB8DevHost {
public:
    // Install the USB host stack and start its worker tasks
    bool begin();

    // Fully uninstall the USB host stack (tasks, client, transfers, PHY) so
    // the OTG controller is free for device mode. Only call with no device
    // attached. The rx queue survives, so receiveFrame()/injectFrame() keep
    // working. One-way: begin() is not re-callable afterwards.
    bool end();

    // Devices enumerated on the port, hubs included; -1 if the host stack is
    // not running.
    int deviceCount();

    // Drive the connect/open state machine (call every loop iteration).
    // Must run in the Arduino loop task: the synchronous command exchange
    // blocks on transfer callbacks dispatched by the USB client task.
    void task();

    // USB device present and interface claimed
    bool isConnected();

    // CAN channel opened (bitrate configured, frames flowing)
    bool isOpened();

    // Set the runtime CAN parameters used the next time the channel opens.
    // Safe to call before the adapter is connected (values are just stored).
    void setCanParams(BitratePreset preset, bool listenOnly);

    // Request that task() close (if open) and reopen the channel with the
    // current runtime parameters. Non-blocking; the work runs in task().
    void requestReopen();

    // Currently configured runtime parameters.
    BitratePreset getBitratePreset();
    bool isListenOnly();

    // Pop the next received CAN frame; returns false if the queue is empty
    bool receiveFrame(CANFrame& frame);

    // DEBUG: push a synthesized frame onto the SAME rx queue the adapter feeds,
    // so it travels the entire ingress path (seen-ID tracking, BLE filter,
    // decode engine) exactly as a real one would. False if the queue is full or
    // absent. Counted separately from real receives, so /usb rx= stays a clean
    // signal for "the car bus is actually talking".
    //
    // This cannot reach the CAN bus: the driver implements no transmit command
    // at all, and injected frames only ever exist in this local queue. The
    // listen-only invariant is untouched.
    bool injectFrame(const CANFrame& frame);
    uint32_t getInjectCount();

    // Stats
    uint32_t getRxCount();
    uint32_t getDropCount();
    uint32_t getErrorFrameCount();

    // Adapter firmware/hardware version ("fw x.y hw x.y" once opened)
    const char* getVersionString();

    String getStatusString();

    // Multi-line USB host diagnostic dump (served at /usb)
    String getDiagString();
};

extern USB8DevHost usb8dev;

#endif // USB8DEV_H
