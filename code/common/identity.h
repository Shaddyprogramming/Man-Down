// =============================================================================
//  identity.h  -  Boot-time check: does this board's MAC match config.h?
// -----------------------------------------------------------------------------
//  Prints the board MAC and a ready-to-paste config line. A mismatch is only a
//  warning (the board still runs) but its peers will drop its frames.
//  Platform-neutral: the caller reads its own MAC.
// =============================================================================
#pragma once

#include <stdint.h>
#include <string.h>

#include "log.h"
#include "node_directory.h"

namespace identity {

inline bool check(const char* role, const uint8_t expected[6], const uint8_t actual[6]) {
    static const char* MOD = "ID";
    char a[20], e[20];
    nodes::format_mac(actual, a, sizeof(a));
    nodes::format_mac(expected, e, sizeof(e));
    if (memcmp(expected, actual, 6) == 0) {
        LOGI(MOD, "%s MAC %s matches config.h", role, a);
        return true;
    }
    LOGW(MOD, "%s MAC is %s but config.h says %s", role, a, e);
    LOGW(MOD, "paste into config: {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}", actual[0],
         actual[1], actual[2], actual[3], actual[4], actual[5]);
    return false;
}

}  // namespace identity
