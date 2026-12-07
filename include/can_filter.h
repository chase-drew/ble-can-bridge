#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include <Arduino.h>
#include "can_frame.h"
#include "config.h"

// =============================================================================
// CAN Message Filter
// =============================================================================
// Filters CAN messages based on configured whitelist

class CANFilter {
public:
    CANFilter();

    // Check if a frame should be forwarded
    bool shouldForward(const CANFrame& frame);

    // Whitelist management
    bool addToWhitelist(uint32_t canId);
    bool removeFromWhitelist(uint32_t canId);
    void clearWhitelist();
    bool isWhitelisted(uint32_t canId);

    // Get stats
    uint32_t getPassedCount() { return passedCount; }
    uint32_t getFilteredCount() { return filteredCount; }
    void resetStats() { passedCount = 0; filteredCount = 0; }

    // Get whitelist info
    size_t getWhitelistSize() { return whitelistSize; }
    uint32_t getWhitelistId(size_t index);

private:
    // Dynamic whitelist (in addition to config.h static list)
    static const size_t MAX_WHITELIST = 64;
    uint32_t whitelist[MAX_WHITELIST];
    size_t whitelistSize;

    uint32_t passedCount;
    uint32_t filteredCount;
};

#endif // CAN_FILTER_H
