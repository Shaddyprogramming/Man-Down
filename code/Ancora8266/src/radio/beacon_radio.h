// =============================================================================
//  beacon_radio.h  -  ESP-NOW broadcast, transmit only
// -----------------------------------------------------------------------------
//  One implementation per platform family (ESP32 / ESP32-C3 through the IDF
//  esp_now API, ESP8266 through espnow.h). Same channel as the rest of the
//  system (cfg::WIFI_CHANNEL), fixed TX power (cfg::anchor::TX_POWER_QDBM),
//  no modem sleep, nothing received.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace beacon_radio {

bool begin();                                   // Wi-Fi STA + ESP-NOW + broadcast peer
bool broadcast(const uint8_t* frame, size_t len);
void own_mac(uint8_t out[6]);
uint32_t random_u32();                          // hardware RNG (beacon jitter)

struct Stats {
    uint32_t sent;
    uint32_t failed;
};
Stats stats();

}  // namespace beacon_radio
