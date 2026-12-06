// =============================================================================
//  radio.h  -  ESP-NOW on ESP8266 (espnow.h, Arduino core 3.1.x)
// -----------------------------------------------------------------------------
//  WIFI_STA, wifi_set_channel(1), role COMBO, sleep off, no encryption.
//  The receive callback copies the frame into a ring buffer and returns.
//  No Serial / LCD inside the callback.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "rx_ring.h"

namespace radio {

bool begin();
bool add_peer(const uint8_t mac[6]);
bool send(const uint8_t mac[6], const uint8_t* data, size_t len);
bool pop(RxFrame& out);
void own_mac(uint8_t out[6]);

struct Stats {
    uint32_t rx_frames;
    uint32_t rx_dropped;     // ring full
    uint32_t rx_unknown_mac;
    uint32_t rx_anchor;      // zone-anchor BEACONs, ignored
    uint32_t tx_ok_mac;
    uint32_t tx_fail_mac;
    uint32_t tx_err;
};
Stats stats();

}  // namespace radio
