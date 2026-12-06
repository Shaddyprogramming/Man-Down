// =============================================================================
//  node_directory.h  -  Node id <-> MAC address <-> roster lookups
//  (platform-neutral, data comes from config.h)
// =============================================================================
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

namespace nodes {

inline bool is_tag(uint8_t node_id) {
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        if (cfg::TAGS[i].id == node_id) return true;
    return false;
}

inline const cfg::TagInfo* tag_info(uint8_t tag_id) {
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        if (cfg::TAGS[i].id == tag_id) return &cfg::TAGS[i];
    return nullptr;
}

// Index of a tag in cfg::TAGS (for per-tag arrays), -1 if unknown.
inline int tag_index(uint8_t tag_id) {
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        if (cfg::TAGS[i].id == tag_id) return (int)i;
    return -1;
}

inline const cfg::AnchorInfo* anchor_info(uint8_t anchor_id) {
    for (size_t i = 0; i < cfg::NUM_ANCHORS; ++i)
        if (cfg::ANCHORS[i].id == anchor_id) return &cfg::ANCHORS[i];
    return nullptr;
}

inline bool is_anchor(uint8_t node_id) { return anchor_info(node_id) != nullptr; }

// Zone name for the LCD / ALARM, nullptr if unknown.
inline const char* zone_name(uint8_t zone_id) {
    for (size_t i = 0; i < cfg::NUM_ZONES; ++i)
        if (cfg::ZONES[i].id == zone_id) return cfg::ZONES[i].name;
    return nullptr;
}

inline const uint8_t* mac_of(uint8_t node_id) {
    if (node_id == proto::NODE_CENTRAL)  return cfg::MAC_CENTRAL;
    if (node_id == proto::NODE_RECEIVER) return cfg::MAC_RECEIVER;
    const cfg::TagInfo* t = tag_info(node_id);
    if (t) return t->mac;
    const cfg::AnchorInfo* a = anchor_info(node_id);
    return a ? a->mac : nullptr;
}

// Every board needs its own MAC: a duplicate makes frames look like they come
// from the wrong node (e.g. MAC_RECEIVER = MAC_CENTRAL), so it is a build error.
constexpr bool mac_eq(const uint8_t* a, const uint8_t* b) {
    for (int i = 0; i < 6; ++i)
        if (a[i] != b[i]) return false;
    return true;
}
constexpr const uint8_t* mac_at(size_t i) {   // 0 central, 1 receiver, then tags, then anchors
    return i == 0 ? cfg::MAC_CENTRAL
         : i == 1 ? cfg::MAC_RECEIVER
         : i < 2 + cfg::NUM_TAGS ? cfg::TAGS[i - 2].mac
                                 : cfg::ANCHORS[i - 2 - cfg::NUM_TAGS].mac;
}
constexpr bool macs_unique() {
    const size_t n = 2 + cfg::NUM_TAGS + cfg::NUM_ANCHORS;
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
            if (mac_eq(mac_at(i), mac_at(j))) return false;
    return true;
}
static_assert(macs_unique(), "two boards share a MAC in common/config (cfg_network / cfg_roster / cfg_zones)");

inline uint8_t id_of_mac(const uint8_t* mac) {
    if (!mac) return proto::NODE_NONE;
    if (memcmp(mac, cfg::MAC_CENTRAL, 6) == 0)  return proto::NODE_CENTRAL;
    if (memcmp(mac, cfg::MAC_RECEIVER, 6) == 0) return proto::NODE_RECEIVER;
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        if (memcmp(mac, cfg::TAGS[i].mac, 6) == 0) return cfg::TAGS[i].id;
    for (size_t i = 0; i < cfg::NUM_ANCHORS; ++i)
        if (memcmp(mac, cfg::ANCHORS[i].mac, 6) == 0) return cfg::ANCHORS[i].id;
    return proto::NODE_NONE;
}

// Short label for logs: "TAG1", "CEN", "RX", "A30"
inline const char* label(uint8_t node_id, char* buf, size_t len) {
    if (node_id == proto::NODE_CENTRAL)       snprintf(buf, len, "CEN");
    else if (node_id == proto::NODE_RECEIVER) snprintf(buf, len, "RX");
    else if (is_anchor(node_id))              snprintf(buf, len, "A%u", (unsigned)node_id);
    else                                      snprintf(buf, len, "TAG%u", (unsigned)node_id);
    return buf;
}

inline void format_mac(const uint8_t* mac, char* buf, size_t len) {
    snprintf(buf, len, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

}  // namespace nodes
