// =============================================================================
//  cfg_roster.h  -  Tags on shift: node id, MAC, worker name, zone
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  Names and zones are shown on the 16x2 LCD: ASCII only, no diacritics,
//  at most 12 characters each (proto::NAME_LEN / ZONE_LEN).
//  The bracelet firmware picks its own entry with the build flag -DTAG_ID=<n>.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace cfg {

struct TagInfo {
    uint8_t     id;        // node id (1, 2, ...)
    uint8_t     mac[6];
    const char* name;      // "Ion"
    const char* zone;      // "Depozit"
};

inline constexpr TagInfo TAGS[] = {
    // id   MAC (placeholder - fill from tools/mac_print)      name    zone
    {  1,  {0xB8, 0x1F, 0x3F, 0xFD, 0xCA, 0x54},              "Ion",  "Depozit" },   // bracelet (C3) b8:1f:3f:fd:ca:54
};

inline constexpr size_t NUM_TAGS = sizeof(TAGS) / sizeof(TAGS[0]);

static_assert(NUM_TAGS >= 1, "at least one tag");

}  // namespace cfg
