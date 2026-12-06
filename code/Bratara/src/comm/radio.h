// =============================================================================
//  radio.h  -  ESP-NOW on ESP32 (Arduino core 3.x)
// -----------------------------------------------------------------------------
//  WIFI_STA, fixed channel, never associated, power save off, no encryption
//  (ESP32 <-> ESP8266 with LMK keys is unstable; the product will use CCMP).
//  Unicast only to known MACs (MAC-level ACK in the send callback).
//
//  The receive callback runs in the Wi-Fi task: it only copies the frame into
//  a FreeRTOS queue and returns. No Serial / SD / LCD there.
//
//  (The central has an identical copy of this module in broker/.)
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

namespace radio {

struct RxFrame {
    uint8_t mac[6];
    int8_t  rssi;
    uint8_t len;
    uint8_t data[proto::MAX_FRAME];
};

// rx_queue must hold RxFrame items.
bool begin(QueueHandle_t rx_queue);
bool add_peer(const uint8_t mac[6]);

// Unicast send (blocking only for a few ms if the ESP-NOW queue is full).
bool send(const uint8_t mac[6], const uint8_t* data, size_t len);

void own_mac(uint8_t out[6]);

struct Stats {
    uint32_t rx_frames;
    uint32_t rx_dropped_queue;    // RX queue full
    uint32_t rx_unknown_mac;
    uint32_t tx_ok_mac;           // MAC-level ACK received
    uint32_t tx_fail_mac;         // no MAC-level ACK
    uint32_t tx_err;              // esp_now_send() error
};
Stats stats();

}  // namespace radio
