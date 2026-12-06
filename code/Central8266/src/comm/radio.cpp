// =============================================================================
//  radio.cpp  -  ESP-NOW wrapper for the ESP8266
// =============================================================================
#include "radio.h"

#include <ESP8266WiFi.h>
#include <espnow.h>
#include <string.h>

#include "config.h"
#include "log.h"
#include "node_directory.h"

namespace radio {

static const char* MOD = "RADIO";

static constexpr uint8_t RING_SLOTS = cfg::rx::RX_RING_SLOTS;
static RxRing<RING_SLOTS> s_ring;

static volatile uint32_t s_rx = 0, s_unknown = 0, s_anchor = 0, s_tx_ok = 0, s_tx_fail = 0, s_tx_err = 0;

// SDK context: copy and return. Never log here.
static void on_recv(uint8_t* mac, uint8_t* data, uint8_t len) {
    s_rx = s_rx + 1;
    if (!mac || !data || len == 0 || len > proto::MAX_FRAME) return;
    const uint8_t id = nodes::id_of_mac(mac);
    if (id == proto::NODE_NONE) {
        s_unknown = s_unknown + 1;
        return;
    }
    // Zone anchors broadcast BEACONs for the bracelet; the receiver has no use
    // for them and they would only crowd the ring.
    if (nodes::is_anchor(id)) {
        s_anchor = s_anchor + 1;
        return;
    }
    s_ring.push(mac, data, len);
}

static void on_sent(uint8_t* mac, uint8_t status) {
    (void)mac;
    if (status == 0) s_tx_ok = s_tx_ok + 1;
    else s_tx_fail = s_tx_fail + 1;
}

bool begin() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleepMode(WIFI_NONE_SLEEP);   // never miss frames to modem sleep
    wifi_set_channel(cfg::WIFI_CHANNEL);
    if (esp_now_init() != 0) {
        LOGE(MOD, "esp_now_init failed");
        return false;
    }
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
    esp_now_register_recv_cb(on_recv);
    esp_now_register_send_cb(on_sent);

    uint8_t mac[6];
    own_mac(mac);
    char s[20];
    nodes::format_mac(mac, s, sizeof(s));
    LOGI(MOD, "ESP-NOW up, channel %u, MAC %s", wifi_get_channel(), s);
    return true;
}

bool add_peer(const uint8_t mac[6]) {
    uint8_t m[6];
    memcpy(m, mac, 6);
    if (esp_now_is_peer_exist(m) > 0) return true;
    if (esp_now_add_peer(m, ESP_NOW_ROLE_COMBO, cfg::WIFI_CHANNEL, nullptr, 0) != 0) {
        LOGE(MOD, "add_peer failed");
        return false;
    }
    return true;
}

bool send(const uint8_t mac[6], const uint8_t* data, size_t len) {
    if (len > proto::MAX_FRAME) return false;
    // The SDK API takes non-const pointers: send from local copies.
    uint8_t m[6];
    uint8_t buf[proto::MAX_FRAME];
    memcpy(m, mac, 6);
    memcpy(buf, data, len);
    if (esp_now_send(m, buf, (int)len) != 0) {
        s_tx_err = s_tx_err + 1;
        return false;
    }
    return true;
}

bool pop(RxFrame& out) { return s_ring.pop(out); }

void own_mac(uint8_t out[6]) { WiFi.macAddress(out); }

Stats stats() { return Stats{s_rx, s_ring.dropped(), s_unknown, s_anchor, s_tx_ok, s_tx_fail, s_tx_err}; }

}  // namespace radio
