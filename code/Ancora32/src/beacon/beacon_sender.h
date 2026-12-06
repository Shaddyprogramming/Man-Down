// =============================================================================
//  beacon_sender.h  -  Builds and schedules the BEACON frames
// -----------------------------------------------------------------------------
//  Every cfg::zone::BEACON_PERIOD_MS (500 ms) +/- BEACON_JITTER_MS/2 random:
//  two anchors that power up together do not keep colliding on air.
//  Frame: 12 B header (src = anchor id, dst = NODE_BROADCAST, QoS 0)
//         + PayloadBeacon {anchor_id, zone}.
//  The bracelet only needs the RSSI; the payload lets the central check the
//  anchor's configuration.
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"

namespace beacon_sender {

void begin(const cfg::AnchorInfo& self, uint32_t now);
// Call often (every few ms). Returns true when a beacon was sent this call.
bool poll(uint32_t now);
uint32_t sent();

}  // namespace beacon_sender
