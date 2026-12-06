// =============================================================================
//  comm_task.cpp
// =============================================================================
#include "comm_task.h"

#include <Arduino.h>
#include <esp_random.h>
#include <string.h>

#include "app/tag_app.h"
#include "config.h"
#include "infer/detection_store.h"
#include "imu/sample_ring.h"
#include "liveness.h"
#include "log.h"
#include "node_directory.h"
#include "qos.h"
#include "radio.h"
#include "stream_sender.h"
#include "fsm/tag_fsm.h"
#include "zone/zone_service.h"

namespace comm {

using namespace proto;
namespace ct = cfg::tag;
static const char* MOD = "COMM";

static qos::Engine  s_qos;
static StreamSender s_stream;
static Liveness     s_central;

// ---------------------------------------------------------------- QoS hooks
static bool raw_send(uint8_t dst, const uint8_t* frame, size_t len, void*) {
    const uint8_t* mac = nodes::mac_of(dst);
    return mac && radio::send(mac, frame, len);
}

static void on_acked(uint8_t, uint8_t type, uint16_t seq, uint16_t key, void*) {
    LOGD(MOD, "ACK for %s seq %u (event %u)", type_name(type), seq, key);
    if (type == MSG_FALL || type == MSG_SOS || type == MSG_SCREAM) {
        tag::FsmEvent e{};
        e.type = tag::FsmEventType::CENTRAL_ACKED;
        e.value = type;
        e.event_id = key;
        if (!tag::post_fsm(e)) LOGE(MOD, "FSM queue full (ACK)");
    }
}

static void on_gave_up(uint8_t, uint8_t type, uint16_t seq, uint16_t key, void*) {
    LOGW(MOD, "%s seq %u (key %u) not acknowledged, given up", type_name(type), seq, key);
}

// ---------------------------------------------------------------- helpers
static void send_hello(uint32_t now) {
    PayloadHello h{ROLE_TAG};
    if (!s_qos.send(NODE_CENTRAL, MSG_HELLO, &h, sizeof(h), qos::qos1(), now))
        LOGW(MOD, "HELLO not queued");
}

static void send_heartbeat(uint32_t now) {
    PayloadHbTag hb;
    hb.state = tag::g_shared.fsm_state.load();
    hb.worn = tag::g_shared.worn.load();
    hb.bpm = tag::g_shared.bpm.load();
    hb.activity_mg = tag::g_shared.activity_mg.load();
    hb.zone = zone_service::current();
    s_qos.send(NODE_CENTRAL, MSG_HB_TAG, &hb, sizeof(hb), qos::qos0(), now);

    // Serial is false when no PC holds the USB port: nothing is printed on a power bank.
    if (cfg::tag::PRINT_STATUS_ON_USB && Serial) {
        const char* z = nodes::zone_name(hb.zone);
        LOGI("STATUS", "%s worn=%u bpm=%u (pulse DC %u AC %u mV) act=%u mg mic=%.4f zone=%s central=%s",
             tag::TagFsm::state_name((TagState)hb.state), hb.worn, hb.bpm, tag::g_shared.pulse_dc_mv.load(),
             tag::g_shared.pulse_ac_mv.load(), hb.activity_mg, tag::g_shared.mic_level_e4.load() / 10000.0,
             z ? z : "?", s_central.online() ? "online" : "OFFLINE");
    }
}

// The trigger window as frag_cnt frames of <= 19 samples (50 -> 19 + 19 + 12).
static void send_imu_window(uint16_t event_id, uint32_t now) {
    static detection::Snapshot snap;
    if (!detection::copy(snap)) {
        LOGW(MOD, "no detection window stored for event %u", event_id);
        return;
    }
    const uint8_t per = IMU_MAX_PER_FRAME;
    const uint8_t cnt = (uint8_t)((snap.n + per - 1) / per);
    for (uint8_t k = 0; k < cnt; ++k) {
        PayloadImuFrag p;
        p.event_id = event_id;
        p.frag_idx = k;
        p.frag_cnt = cnt;
        const uint16_t first = (uint16_t)k * per;
        p.n = (uint8_t)((snap.n - first) < per ? (snap.n - first) : per);
        memcpy(p.s, snap.raw[first], (size_t)p.n * IMU_AXES * sizeof(int16_t));
        if (!s_qos.send(NODE_CENTRAL, MSG_IMU_FRAG, &p, imu_payload_len(p.n), qos::qos0(), now))
            LOGW(MOD, "IMU_FRAG %u/%u not sent", k + 1, cnt);
    }
    LOGI(MOD, "IMU window of event %u sent in %u fragments", event_id, cnt);
}

static void handle_rx(const radio::RxFrame& f, uint32_t now) {
    MsgHeader h;
    if (parse_header(f.data, f.len, h) != PARSE_OK) return;
    if (nodes::id_of_mac(f.mac) != h.src) {
        LOGW(MOD, "src %u does not match sender MAC, dropped", h.src);
        return;
    }
    // Zone anchors: broadcast BEACON, QoS 0, only their RSSI matters.
    if (h.type == MSG_BEACON) {
        if (nodes::is_anchor(h.src)) zone_service::on_rssi(h.src, f.rssi, now);
        return;
    }
    if (h.src == NODE_CENTRAL) zone_service::on_rssi(NODE_CENTRAL, f.rssi, now);   // if configured as anchor
    const qos::RxVerdict v = s_qos.on_receive(f.data, f.len, now, h);
    if (v == qos::RxVerdict::INVALID || v == qos::RxVerdict::NOT_FOR_US ||
        v == qos::RxVerdict::UNKNOWN_SRC)
        return;
    if (h.src == NODE_CENTRAL) s_central.seen(now);
    if (v != qos::RxVerdict::DELIVER) return;

    switch (h.type) {
        case MSG_HB_CENTRAL: {
            PayloadHbCentral hb;
            read_payload(f.data, f.len, hb);
            LOGD(MOD, "HB central: tag_online=%u rx_online=%u rssi=%d", hb.tag_online, hb.rx_online, f.rssi);
            break;
        }
        case MSG_NOTIFY: {
            PayloadNotify n;
            read_payload(f.data, f.len, n);
            LOGI(MOD, "NOTIFY event %u status %u%s", n.event_id, n.status,
                 (h.flags & FLAG_RETAINED) ? " (retained)" : "");
            tag::FsmEvent e{};
            e.type = tag::FsmEventType::NOTIFY;
            e.value = n.status;
            e.hdr_flags = h.flags;
            e.event_id = n.event_id;
            if (!tag::post_fsm(e)) LOGE(MOD, "FSM queue full (NOTIFY)");
            break;
        }
        default:
            LOGD(MOD, "unexpected %s from %u", type_name(h.type), h.src);
            break;
    }
}

static void handle_tx(const tag::TxRequest& r, uint32_t now) {
    if (r.type == tag::TX_IMU_WINDOW) {
        send_imu_window(r.key, now);
        return;
    }
    if (r.type == tag::TX_CANCEL_EVENT) {
        const uint8_t n = s_qos.cancel_key(NODE_CENTRAL, r.key);
        if (n) LOGI(MOD, "event %u closed: %u pending frame(s) dropped", r.key, n);
        return;
    }
    const qos::SendOptions o = r.qos1 ? qos::qos1(r.key, r.supersede) : qos::qos0();
    if (!s_qos.send(NODE_CENTRAL, r.type, r.payload, r.len, o, now))
        LOGE(MOD, "%s could not be queued (outbox full?)", type_name(r.type));
    else
        LOGI(MOD, "%s sent (event %u)", type_name(r.type), r.key);
}

// ---------------------------------------------------------------- API
bool init() {
    if (!radio::begin(tag::rx_queue())) return false;
    if (!radio::add_peer(cfg::MAC_CENTRAL)) return false;
    s_qos.begin(tag::SELF_ID, (uint16_t)esp_random(), raw_send, nullptr);
    s_qos.add_peer(NODE_CENTRAL);
    s_qos.set_acked_cb(on_acked);
    s_qos.set_gave_up_cb(on_gave_up);
    s_stream.begin(g_imu_ring.total());
    zone_service::begin();
    return true;
}

void task(void*) {
    static radio::RxFrame f;
    static tag::TxRequest r;
    uint32_t last_hb = 0;
    uint32_t last_stats = 0;

    send_hello(millis());

    for (;;) {
        if (xQueueReceive(tag::rx_queue(), &f, pdMS_TO_TICKS(ct::COMM_TICK_MS)) == pdTRUE) {
            do {
                handle_rx(f, millis());
            } while (xQueueReceive(tag::rx_queue(), &f, 0) == pdTRUE);
        }

        const uint32_t now = millis();
        while (xQueueReceive(tag::tx_queue(), &r, 0) == pdTRUE) handle_tx(r, now);

        s_qos.poll(now);
        zone_service::tick(now);

        if (now - last_hb >= cfg::link::HB_PERIOD_MS) {
            last_hb = now;
            send_heartbeat(now);
        }

        if (s_central.update(now)) {
            const bool on = s_central.online();
            tag::g_shared.central_online.store(on);
            tag::FsmEvent e{};
            e.type = tag::FsmEventType::CENTRAL_LINK;
            e.value = on ? 1 : 0;
            tag::post_fsm(e);
            if (on) {
                LOGI(MOD, "central online");
                if (s_central.lost_count() > 0) send_hello(now);   // central may have rebooted
            } else {
                LOGW(MOD, "central LOST (no frame for %lu ms)", (unsigned long)cfg::link::NODE_LOST_MS);
            }
        }

        if (tag::g_shared.stream_mode.load()) s_stream.poll(s_qos, NODE_CENTRAL, now);

        if (now - last_stats >= cfg::tag::COMM_STATS_PERIOD_MS) {
            last_stats = now;
            const qos::Stats& q = s_qos.stats();
            const radio::Stats rs = radio::stats();
            LOGI(MOD, "tx %lu (mac fail %lu) rtx %lu acks %lu/%lu dup %lu pending %u rx %lu drop %lu",
                 (unsigned long)q.tx_frames, (unsigned long)rs.tx_fail_mac, (unsigned long)q.retransmits,
                 (unsigned long)q.acks_rx, (unsigned long)q.acks_tx, (unsigned long)q.duplicates,
                 s_qos.pending(NODE_CENTRAL), (unsigned long)rs.rx_frames, (unsigned long)rs.rx_dropped_queue);
            if (tag::g_shared.stream_mode.load())
                LOGI(MOD, "stream: %lu frames, %lu samples lost", (unsigned long)s_stream.frames_sent(),
                     (unsigned long)s_stream.samples_lost());
        }
    }
}

}  // namespace comm
