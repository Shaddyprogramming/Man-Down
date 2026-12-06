// =============================================================================
//  Zone anchor - main.cpp  (man-down demo)
// -----------------------------------------------------------------------------
//  Boot:  Serial -> look up own MAC in cfg::ANCHORS -> ESP-NOW broadcast
//  Loop:  BEACON every ~500 ms, LED, stats every 30 s. Nothing is received.
//
//  Modules
//    radio/   ESP-NOW broadcast (ESP32 / ESP32-C3 / ESP8266)
//    beacon/  frame building + jittered schedule
//    sys/     LED
//  Configuration: common/config/cfg_zones.h (zones, anchors, timing) and
//                 common/config/cfg_anchor.h (LED, TX power).
// =============================================================================
#include <Arduino.h>

#include "beacon/beacon_sender.h"
#include "config.h"
#include "log.h"
#include "node_directory.h"
#include "radio/beacon_radio.h"
#include "sys/anchor_led.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

static const char* MOD = "ANCHOR";
static const cfg::AnchorInfo* s_self = nullptr;
static bool     s_radio_ok = false;
static uint8_t  s_mac[6];
static uint32_t s_last_stats = 0, s_last_complaint = 0;

static const cfg::AnchorInfo* find_self(const uint8_t mac[6]) {
    for (size_t i = 0; i < cfg::NUM_ANCHORS; ++i)
        if (memcmp(cfg::ANCHORS[i].mac, mac, 6) == 0) return &cfg::ANCHORS[i];
    return nullptr;
}

static void complain_not_listed() {
    char m[20];
    nodes::format_mac(s_mac, m, sizeof(m));
    LOGE(MOD, "MAC %s is not in cfg::ANCHORS (common/config/cfg_zones.h): no beacons", m);
    LOGE(MOD, "paste into ANCHORS: {  3x,  {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X},  <zone>,  0 },",
         s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5]);
}

void setup() {
    Serial.begin(cfg::anchor::SERIAL_BAUD);
    delay(300);   // USB CDC enumeration (C3) / bootloader noise (ESP8266)
    anchor_led::begin();
    LOGI(MOD, "man-down zone anchor, fw %s", FW_VERSION);

    beacon_radio::own_mac(s_mac);   // valid before Wi-Fi starts on both platforms
    s_self = find_self(s_mac);
    if (!s_self) {
        complain_not_listed();
        anchor_led::error(millis());
        return;
    }
    const char* zn = nodes::zone_name(s_self->zone);
    LOGI(MOD, "I am A%u, zone %u (%s), RSSI offset %d dB", s_self->id, s_self->zone, zn ? zn : "?",
         s_self->rssi_offset_db);

    s_radio_ok = beacon_radio::begin();
    if (!s_radio_ok) {
        anchor_led::error(millis());
        return;
    }
    beacon_sender::begin(*s_self, millis());
}

void loop() {
    const uint32_t now = millis();

    if (s_self && s_radio_ok) {
        if (beacon_sender::poll(now)) anchor_led::beacon(now);
    } else if (now - s_last_complaint >= cfg::anchor::NOT_LISTED_LOG_MS) {
        s_last_complaint = now;
        if (!s_self) complain_not_listed();
        else LOGE(MOD, "radio did not start, check the board / power supply");
    }
    anchor_led::update(now);

    if (now - s_last_stats >= cfg::anchor::STATS_PERIOD_MS) {
        s_last_stats = now;
        const beacon_radio::Stats s = beacon_radio::stats();
        LOGI(MOD, "up %lu s, beacons %lu, failed %lu", (unsigned long)(now / 1000), (unsigned long)s.sent,
             (unsigned long)s.failed);
    }
    delay(2);   // nothing urgent: keep the idle task fed and the power low
}
