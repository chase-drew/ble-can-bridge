#include "can_filter.h"

CANFilter::CANFilter()
    : whitelistSize(0)
    , passedCount(0)
    , filteredCount(0) {

    // Initialize whitelist from config.h
    for (size_t i = 0; i < CAN_ID_WHITELIST_SIZE && i < MAX_WHITELIST; i++) {
        whitelist[whitelistSize++] = CAN_ID_WHITELIST[i];
    }
}

bool CANFilter::shouldForward(const CANFrame& frame) {
    if (!frame.valid) {
        filteredCount++;
        return false;
    }

    // Check whitelist
    if (isWhitelisted(frame.id)) {
        passedCount++;
        return true;
    }

    filteredCount++;
    return false;
}

bool CANFilter::isWhitelisted(uint32_t canId) {
    for (size_t i = 0; i < whitelistSize; i++) {
        if (whitelist[i] == canId) {
            return true;
        }
    }
    return false;
}

bool CANFilter::addToWhitelist(uint32_t canId) {
    // Check if already in list
    if (isWhitelisted(canId)) {
        return true;
    }

    // Check if list is full
    if (whitelistSize >= MAX_WHITELIST) {
        return false;
    }

    whitelist[whitelistSize++] = canId;
    return true;
}

bool CANFilter::removeFromWhitelist(uint32_t canId) {
    for (size_t i = 0; i < whitelistSize; i++) {
        if (whitelist[i] == canId) {
            // Shift remaining elements
            for (size_t j = i; j < whitelistSize - 1; j++) {
                whitelist[j] = whitelist[j + 1];
            }
            whitelistSize--;
            return true;
        }
    }
    return false;
}

void CANFilter::clearWhitelist() {
    whitelistSize = 0;
}

uint32_t CANFilter::getWhitelistId(size_t index) {
    if (index < whitelistSize) {
        return whitelist[index];
    }
    return 0;
}
