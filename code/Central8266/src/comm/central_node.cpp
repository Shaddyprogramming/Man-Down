// =============================================================================
//  central_node.cpp  -  "receiver IS the central" (env receptor_central)
// -----------------------------------------------------------------------------
//  Same API as central_link.cpp, so app/, ui/ and main.cpp do not change. But
//  instead of a radio link to an ESP32 central, this board IS the central:
//    * talks to the bracelet(s): QoS 1 / dedup, HB_CENTRAL 1 Hz, Last Will 5 s
//    * runs the same risk engine as the ESP32 central (common/risk/)
//    * ALARM / STATE from the engine go straight to the local alarm store,
//      the supervisor's ALARM_ACK straight back into the engine
//    * its HB_CENTRAL also serves as a zone anchor (cfg::CENTRAL_ANCHOR_ZONE)
//  No SD card on this build: events print on Serial as CSV lines only, IMU
//  windows and STREAM frames are dropped, an open alarm does not survive a reset.
// =============================================================================
#include "central_link.h"

#include <Arduino.h>

#include "config.h"
#include "liveness.h"
#include "log.h"
#include "node_directory.h"
#include "qos.h"
#include "radio.h"
#include "risk/risk_engine.h"

namespace central_link {

using namespace proto;
namespace cr = cfg::rx;
namespace cc = cfg::central;
static const char* MOD = "CENTRAL";

static qos::Engine      s_qos;
static risk::RiskEngine s_eng;
static DeliverFn        s_deliver = nullptr;
static uint32_t         s_last_hb = 0, s_last_tick = 0, s_imu_dropped = 0;

struct TagLink {
    Liveness live;
    bool     have_clock = false;
    uint32_t remote_t = 0, local_t = 0;   // sender t_ms <-> our millis() (late FALL keeps its age)
};
static TagLink s_tags[cfg::NUM_TAGS];

// Calls into the engine are queued and run from poll(): the engine must never
// re-enter itself, and the UI must not see the store change under its feet.
static constexpr uint8_t PENDING = 4;
static uint16_t s_delivered[PENDING];   // ALARMs shown on the LCD = "receiver ACKed"
static uint8_t  s_n_delivered = 0;
static PayloadAlarmAck s_acks[PENDING]; // supervisor button
static uint8_t  s_n_acks = 0;

static TagLink* tag_link(uint8_t id) {
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        if (cfg::TAGS[i].id == id) return &s_tags[i];
    return nullptr;
}

// ---------------------------------------------------------------- risk engine I/O
static void deliver_local(uint8_t type, const void* p, size_t len, bool retained) {
    MsgHeader h{};
    h.type = type;
    h.src = NODE_CENTRAL;
    h.dst = NODE_RECEIVER;
    h.flags = retained ? FLAG_RETAINED : 0;
    if (s_deliver) s_deliver(h, static_cast<const uint8_t*>(p), len, millis());
}

static void io_send_alarm(const PayloadAlarm& a, bool retained) {
    deliver_local(MSG_ALARM, &a, sizeof(a), retained);
    if (s_n_delivered < PENDING) s_delivered[s_n_delivered++] = a.event_id;
}
static void io_send_state(const PayloadState& s, bool retained) { deliver_local(MSG_STATE, &s, sizeof(s), retained); }
static void io_send_notify(uint8_t tag, const PayloadNotify& n, bool retained) {
    if (!s_qos.send(tag, MSG_NOTIFY, &n, sizeof(n), qos::qos1(n.event_id, true, retained ? FLAG_RETAINED : 0), millis()))
        LOGE(MOD, "NOTIFY to TAG%u not queued", tag);
}
static void io_cancel_alarm(uint16_t) {}   // nothing in flight: the ALARM never leaves this board
static void io_log(uint8_t tag, uint16_t event_id, const char* type, uint8_t level, uint8_t p_fall,
                   uint16_t peak_mg, uint8_t worn, uint8_t bpm, const char* note) {
    // Same line as the ESP32 central's serial_csv.cpp: tools/plot_serial.py works unchanged.
    mdlog::line("CSV,EV,%lu,%u,%u,%s,R%u,%.3f,%u,%u,%u,%s", (unsigned long)millis(), tag, event_id, type, level,
                p_fall / 255.0, peak_mg, worn, bpm, note);
}
static void io_log_hb(const risk::TagRuntime& t, int8_t rssi, uint32_t now) {
    const char* z = nodes::zone_name(t.zone_now);
    mdlog::line("CSV,HB,%lu,%u,%u,%u,%u,%u,%u,%d,%s", (unsigned long)now, t.id, t.hb_state, t.worn, t.bpm,
                t.activity_mg, s_eng.effective_level(t), rssi, z ? z : "");
}
static void io_expect_imu(uint8_t, uint16_t) {}
// shortcut: no NVS mirror, an open alarm is lost on a reset; upgrade = EEPROM/LittleFS like event_persist.cpp
static void io_persist(const risk::TagRuntime&) {}

static const risk::RiskIo kIo = {
    io_send_alarm, io_send_state, io_send_notify, io_cancel_alarm,
    io_log, io_log_hb, io_expect_imu, io_persist,
};

// ---------------------------------------------------------------- radio side
static bool raw_send(uint8_t dst, const uint8_t* frame, size_t len, void*) {
    const uint8_t* mac = nodes::mac_of(dst);
    return mac && radio::send(mac, frame, len);
}

static void on_gave_up(uint8_t peer, uint8_t type, uint16_t seq, uint16_t key, void*) {
    LOGW(MOD, "%s seq %u (key %u) to node %u not acknowledged, given up", type_name(type), seq, key, peer);
}

template <typename T>
static T payload(const RxFrame& f) {
    T v;
    read_payload(f.data, f.len, v);
    return v;
}

static void handle(const RxFrame& f, uint32_t now) {
    MsgHeader h;
    if (parse_header(f.data, f.len, h) != PARSE_OK) return;
    if (nodes::id_of_mac(f.mac) != h.src) return;
    TagLink* t = tag_link(h.src);
    if (!t) return;   // only bracelets talk to this board
    const qos::RxVerdict v = s_qos.on_receive(f.data, f.len, now, h);
    if (v == qos::RxVerdict::INVALID || v == qos::RxVerdict::NOT_FOR_US || v == qos::RxVerdict::UNKNOWN_SRC)
        return;
    t->live.seen(now);
    if (!(h.flags & FLAG_RETRANSMIT)) {
        t->remote_t = h.t_ms;
        t->local_t = now;
        t->have_clock = true;
    }
    if (v != qos::RxVerdict::DELIVER) return;

    switch (h.type) {
        case MSG_HB_TAG: s_eng.on_hb(h.src, payload<PayloadHbTag>(f), 0, now); break;
        case MSG_FALL: {
            // Date the fall when it was built, not when it arrived after retries (T11).
            const int32_t age = (int32_t)(t->remote_t - h.t_ms);
            const uint32_t t_event = (t->have_clock && age >= 0) ? t->local_t - (uint32_t)age : now;
            LOGI(MOD, "FALL from TAG%u%s", h.src, (h.flags & FLAG_RETRANSMIT) ? " (retransmitted)" : "");
            s_eng.on_fall(h.src, payload<PayloadFall>(f), t_event, now);
            break;
        }
        case MSG_CANCEL: s_eng.on_cancel(h.src, payload<PayloadCancel>(f), now); break;
        case MSG_SOS:    s_eng.on_sos(h.src, payload<PayloadSos>(f), now); break;
        case MSG_SCREAM: s_eng.on_scream(h.src, payload<PayloadScream>(f), now); break;
        case MSG_HELLO:
            LOGI(MOD, "HELLO from TAG%u", h.src);
            s_eng.on_tag_hello(h.src, now);
            break;
        case MSG_IMU_FRAG:
        case MSG_STREAM:
            s_imu_dropped++;   // no SD card on this build
            break;
        default:
            LOGD(MOD, "unexpected %s from %u", type_name(h.type), h.src);
            break;
    }
}

static void run_pending(uint32_t now) {
    while (s_n_acks) {
        const PayloadAlarmAck a = s_acks[0];
        memmove(s_acks, s_acks + 1, --s_n_acks * sizeof(s_acks[0]));
        s_eng.on_alarm_ack(a, now);
    }
    while (s_n_delivered) {
        const uint16_t ev = s_delivered[0];
        memmove(s_delivered, s_delivered + 1, --s_n_delivered * sizeof(s_delivered[0]));
        s_eng.on_alarm_delivered(ev, now);
    }
}

// ---------------------------------------------------------------- API (central_link.h)
bool begin(DeliverFn on_message, LinkFn) {
    s_deliver = on_message;
    if (!radio::begin()) return false;
    s_qos.begin(NODE_CENTRAL, (uint16_t)ESP.random(), raw_send, nullptr);
    s_qos.set_gave_up_cb(on_gave_up);
    bool ok = true;
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
        ok = radio::add_peer(cfg::TAGS[i].mac) && s_qos.add_peer(cfg::TAGS[i].id) && ok;
    if (!ok) LOGE(MOD, "peer registration failed (QOS_MAX_PEERS too small?)");
    s_eng.begin(kIo, millis());
    const char* z = nodes::zone_name(cfg::CENTRAL_ANCHOR_ZONE);
    LOGI(MOD, "receiver + central on one board, no SD; zone anchor: %s", z ? z : "off");
    return ok;
}

void poll(uint32_t now) {
    static RxFrame f;
    for (uint8_t i = 0; i < cr::RX_FRAMES_PER_LOOP && radio::pop(f); ++i) handle(f, now);
    s_qos.poll(now);

    if (now - s_last_hb >= cfg::link::HB_PERIOD_MS) {   // also the zone-anchor signal
        s_last_hb = now;
        PayloadHbCentral hb{0, 1};
        for (size_t i = 0; i < cfg::NUM_TAGS && i < 8; ++i)
            if (s_tags[i].live.online()) hb.tag_online |= (uint8_t)(1u << i);
        for (size_t i = 0; i < cfg::NUM_TAGS; ++i)
            s_qos.send(cfg::TAGS[i].id, MSG_HB_CENTRAL, &hb, sizeof(hb), qos::qos0(), now);
    }
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i) {
        if (!s_tags[i].live.update(now)) continue;
        LOGW(MOD, "TAG%u %s", cfg::TAGS[i].id, s_tags[i].live.online() ? "online" : "LOST (Last Will)");
        s_eng.on_tag_link(cfg::TAGS[i].id, s_tags[i].live.online(), now);
    }
    if (now - s_last_tick >= cc::RISK_TICK_MS) {
        s_last_tick = now;
        s_eng.tick(now);
    }
    run_pending(now);
}

bool send(uint8_t type, const void* p, size_t len, bool, uint16_t, uint32_t) {
    if (type != MSG_ALARM_ACK || len < sizeof(PayloadAlarmAck) || s_n_acks >= PENDING) return false;
    memcpy(&s_acks[s_n_acks++], p, sizeof(PayloadAlarmAck));
    return true;
}

bool central_online() { return true; }     // it is this board
bool central_ever_seen() { return true; }

void print_stats() {
    const qos::Stats& q = s_qos.stats();
    const radio::Stats r = radio::stats();
    LOGI(MOD, "tx %lu (mac fail %lu) rtx %lu acks rx/tx %lu/%lu dup %lu gave_up %lu rx %lu (ring drop %lu, beacons %lu, IMU/STREAM dropped %lu)",
         (unsigned long)q.tx_frames, (unsigned long)r.tx_fail_mac, (unsigned long)q.retransmits,
         (unsigned long)q.acks_rx, (unsigned long)q.acks_tx, (unsigned long)q.duplicates, (unsigned long)q.gave_up,
         (unsigned long)r.rx_frames, (unsigned long)r.rx_dropped, (unsigned long)r.rx_anchor,
         (unsigned long)s_imu_dropped);
}

}  // namespace central_link
