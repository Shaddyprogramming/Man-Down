// =============================================================================
//  radio.cpp  -  ESP-NOW wrapper for ESP32 / ESP32-C3, Arduino core 3.x
// =============================================================================
#include "radio.h"

#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/task.h>
#include <string.h>

#include "config.h"
#include "log.h"
#include "node_directory.h"

namespace radio {

static const char* MOD = "RADIO";
static QueueHandle_t s_rx_q = nullptr;

static volatile uint32_t s_rx_frames = 0, s_rx_dropped = 0, s_rx_unknown = 0;
static volatile uint32_t s_tx_ok = 0, s_tx_fail = 0, s_tx_err = 0;

// ---------------------------------------------------------------- callbacks
// Wi-Fi task context: copy and return. Never log here.
static void on_recv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    s_rx_frames = s_rx_frames + 1;
    if (!info || !data || len <= 0 || len > (int)proto::MAX_FRAME) return;
    if (nodes::id_of_mac(info->src_addr) == proto::NODE_NONE) {
        s_rx_unknown = s_rx_unknown + 1;
        return;
    }
    RxFrame f;
    memcpy(f.mac, info->src_addr, 6);
    f.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
    f.len  = (uint8_t)len;
    memcpy(f.data, data, (size_t)len);
    if (xQueueSend(s_rx_q, &f, 0) != pdTRUE) s_rx_dropped = s_rx_dropped + 1;
}

// The send-callback signature changed inside core 3.x (IDF 5.5 passes a
// wifi_tx_info_t instead of the destination MAC).
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void on_sent(const esp_now_send_info_t* info, esp_now_send_status_t status) {
    (void)info;
#else
static void on_sent(const uint8_t* mac, esp_now_send_status_t status) {
    (void)mac;
#endif
    if (status == ESP_NOW_SEND_SUCCESS) s_tx_ok = s_tx_ok + 1;
    else s_tx_fail = s_tx_fail + 1;
}

// ---------------------------------------------------------------- API
bool begin(QueueHandle_t rx_queue) {
    s_rx_q = rx_queue;

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    esp_wifi_set_ps(WIFI_PS_NONE);   // never miss frames to modem sleep
    if (esp_wifi_set_channel(cfg::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        LOGE(MOD, "cannot set channel %u", cfg::WIFI_CHANNEL);
        return false;
    }
    if (esp_wifi_set_max_tx_power(cfg::tag::TX_POWER_QDBM) != ESP_OK)
        LOGW(MOD, "cannot set TX power, using the default");
    if (esp_now_init() != ESP_OK) {
        LOGE(MOD, "esp_now_init failed");
        return false;
    }
    esp_now_register_recv_cb(on_recv);
    esp_now_register_send_cb(on_sent);

    uint8_t mac[6];
    own_mac(mac);
    char s[20];
    nodes::format_mac(mac, s, sizeof(s));
    int8_t q = 0;
    esp_wifi_get_max_tx_power(&q);
    LOGI(MOD, "ESP-NOW up, channel %u, MAC %s, TX %.2f dBm, IDF %s", cfg::WIFI_CHANNEL, s, q / 4.0,
         esp_get_idf_version());
    return true;
}

bool add_peer(const uint8_t mac[6]) {
    if (esp_now_is_peer_exist(mac)) return true;
    esp_now_peer_info_t p;
    memset(&p, 0, sizeof(p));
    memcpy(p.peer_addr, mac, 6);
    p.channel = cfg::WIFI_CHANNEL;
    p.ifidx   = WIFI_IF_STA;
    p.encrypt = false;
    const esp_err_t e = esp_now_add_peer(&p);
    if (e != ESP_OK) {
        LOGE(MOD, "add_peer failed: %s", esp_err_to_name(e));
        return false;
    }
    return true;
}

bool send(const uint8_t mac[6], const uint8_t* data, size_t len) {
    if (len > proto::MAX_FRAME) return false;
    for (int i = 0; i < cfg::radio::NO_MEM_RETRIES; ++i) {
        const esp_err_t e = esp_now_send(mac, data, len);
        if (e == ESP_OK) return true;
        if (e != ESP_ERR_ESPNOW_NO_MEM) {
            s_tx_err = s_tx_err + 1;
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(cfg::radio::NO_MEM_WAIT_MS));
    }
    s_tx_err = s_tx_err + 1;
    return false;
}

void own_mac(uint8_t out[6]) { esp_read_mac(out, ESP_MAC_WIFI_STA); }

Stats stats() {
    return Stats{s_rx_frames, s_rx_dropped, s_rx_unknown, s_tx_ok, s_tx_fail, s_tx_err};
}

}  // namespace radio
