// =============================================================================
//  beacon_radio.cpp
// =============================================================================
#include "beacon_radio.h"

#include <string.h>

#include "config.h"
#include "log.h"
#include "node_directory.h"
#include "protocol.h"

#if defined(ESP8266)
#include <ESP8266WiFi.h>
#include <espnow.h>
#else
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_random.h>
#include <esp_wifi.h>
#endif

namespace beacon_radio {

static const char* MOD = "RADIO";
static uint8_t  BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint32_t s_sent = 0, s_failed = 0;

#if defined(ESP8266)
// ---------------------------------------------------------------- ESP8266
bool begin() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setOutputPower(cfg::anchor::TX_POWER_QDBM / 4.0f);
    wifi_set_channel(cfg::WIFI_CHANNEL);
    if (esp_now_init() != 0) {
        LOGE(MOD, "esp_now_init failed");
        return false;
    }
    esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);
    if (esp_now_add_peer(BCAST, ESP_NOW_ROLE_SLAVE, cfg::WIFI_CHANNEL, nullptr, 0) != 0) {
        LOGE(MOD, "broadcast peer failed");
        return false;
    }
    LOGI(MOD, "ESP-NOW up (ESP8266), channel %u, TX %.2f dBm", cfg::WIFI_CHANNEL,
         cfg::anchor::TX_POWER_QDBM / 4.0);
    return true;
}

bool broadcast(const uint8_t* frame, size_t len) {
    const bool ok = esp_now_send(BCAST, const_cast<uint8_t*>(frame), (uint8_t)len) == 0;
    if (ok) s_sent++;
    else s_failed++;
    return ok;
}

void own_mac(uint8_t out[6]) { WiFi.macAddress(out); }
uint32_t random_u32() { return os_random(); }

#else
// ---------------------------------------------------------------- ESP32 / C3
bool begin() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_wifi_set_channel(cfg::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        LOGE(MOD, "cannot set channel %u", cfg::WIFI_CHANNEL);
        return false;
    }
    if (esp_wifi_set_max_tx_power(cfg::anchor::TX_POWER_QDBM) != ESP_OK)
        LOGW(MOD, "cannot set TX power, using the default");
    if (esp_now_init() != ESP_OK) {
        LOGE(MOD, "esp_now_init failed");
        return false;
    }
    esp_now_peer_info_t p;
    memset(&p, 0, sizeof(p));
    memcpy(p.peer_addr, BCAST, 6);
    p.channel = cfg::WIFI_CHANNEL;
    p.ifidx   = WIFI_IF_STA;
    p.encrypt = false;
    const esp_err_t e = esp_now_add_peer(&p);
    if (e != ESP_OK) {
        LOGE(MOD, "broadcast peer failed: %s", esp_err_to_name(e));
        return false;
    }
    int8_t q = 0;
    esp_wifi_get_max_tx_power(&q);
    LOGI(MOD, "ESP-NOW up, channel %u, TX %.2f dBm, IDF %s", cfg::WIFI_CHANNEL, q / 4.0, esp_get_idf_version());
    return true;
}

bool broadcast(const uint8_t* frame, size_t len) {
    // Broadcast: no MAC-level ACK, the result only says it left the queue.
    const bool ok = esp_now_send(BCAST, frame, len) == ESP_OK;
    if (ok) s_sent++;
    else s_failed++;
    return ok;
}

void own_mac(uint8_t out[6]) { esp_read_mac(out, ESP_MAC_WIFI_STA); }
uint32_t random_u32() { return esp_random(); }
#endif

Stats stats() { return Stats{s_sent, s_failed}; }

}  // namespace beacon_radio
