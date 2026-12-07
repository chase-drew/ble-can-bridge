#ifndef CAN_FRAME_H
#define CAN_FRAME_H

#include <Arduino.h>

// CAN frame structure
struct CANFrame {
    uint32_t id;          // CAN ID (11-bit standard or 29-bit extended)
    uint8_t  dlc;         // Data Length Code (0-8)
    uint8_t  data[8];     // Data bytes
    bool     extended;    // Extended frame flag (29-bit ID)
    bool     rtr;         // Remote Transmission Request flag
    uint32_t timestamp;   // Device timestamp in milliseconds
    bool     valid;       // Parse success flag
};

#endif // CAN_FRAME_H
