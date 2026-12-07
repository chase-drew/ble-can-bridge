#ifndef PW_RULES_H
#define PW_RULES_H

#include <string.h>

// Password rule for the hotspot (WPA2 passphrase: 8-63 printable ASCII) and,
// for simplicity, the OTA password too. Arduino-free so `pio test -e native`
// can pin it.
inline bool passwordOk(const char* s) {
    size_t n = s ? strlen(s) : 0;
    if (n < 8 || n > 63) return false;
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c > 0x7e) return false;
    }
    return true;
}

#endif // PW_RULES_H
