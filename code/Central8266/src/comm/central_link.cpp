// =============================================================================
//  central_link.cpp
// =============================================================================
#include "central_link.h"

#include <Arduino.h>

#include "config.h"
#include "liveness.h"
#include "log.h"
#include "node_directory.h"
#include "qos.h"
#include "radio.h"

namespace central_link {

using namespace proto;
namespace cr = cfg::rx;
static const char* MOD = "LINK";

static qos::Engine s_qos;
static Liveness    s_central;
static DeliverFn   s_deliver = nullptr;
static LinkFn      s_link = nullptr;
static uint32_t    s_last_hb = 0;

static bool raw_send(uint8_t dst, const uint8_t* frame, size_t len, void*) {
    const uint8_t* mac = nodes::mac_of(dst);
    return mac && radio::send(mac, frame, len);
}

static void on_gave_up(uint8_t, uint8_t type, uint16_t seq, uint16_t key, void*) {
    LOGW(MOD, "%s seq %u (key %u) not acknowledged, given up", type_name(type), seq, key);
}

static void send_hello(uint32_t now) {
    PayloadHello h{ROLE_RECEIVER};
    s_qos.send(NODE_CENTRAL, MSG_HELLO, &h, sizeof(h), qos::qos1(), now);
}

bool begin(DeliverFn on_message, LinkFn on_link) {
    s_deliver = on_message;
    s_link = on_link;
    if (!radio::begin()) return false;
    if (!radio::add_peer(cfg::MAC_CENTRAL)) return false;
    s_qos.begin(NODE_RECEIVER, (uint16_t)ESP.random(), raw_send, nullptr);
    s_qos.add_peer(NODE_CENTRAL);
    s_qos.set_gave_up_cb(on_gave_up);
    send_hello(millis());
    return true;
}

static void handle(const RxFrame& f, uint32_t now) {
    MsgHeader h;
    if (parse_header(f.data, f.len, h) != PARSE_OK) return;
    if (nodes::id_of_mac(f.mac) != h.src) return;
    const qos::RxVerdict v = s_qos.on_receive(f.data, f.len, now, h);
    if (v == qos::RxVerdict::INVALID || v == qos::RxVerdict::NOT_FOR_US || v == qos::RxVerdict::UNKNOWN_SRC)
        return;
    if (h.src == NODE_CENTRAL) s_central.seen(now);
    if (v != qos::RxVerdict::DELIVER) return;
    if (s_deliver) s_deliver(h, f.data + HEADER_SIZE, f.len - HEADER_SIZE, now);
}

void poll(uint32_t now) {
    // Bounded: a burst of frames is spread over several loop() passes.
    static RxFrame f;
    for (uint8_t i = 0; i < cr::RX_FRAMES_PER_LOOP && radio::pop(f); ++i) handle(f, now);

    s_qos.poll(now);

    if (now - s_last_hb >= cfg::link::HB_PERIOD_MS) {
        s_last_hb = now;
        s_qos.send(NODE_CENTRAL, MSG_HB_RX, nullptr, 0, qos::qos0(), now);
    }

    if (s_central.update(now)) {
        const bool on = s_central.online();
        if (on) {
            LOGI(MOD, "central online");
            if (s_central.lost_count() > 0) send_hello(now);   // it may have rebooted
        } else {
            LOGW(MOD, "central LOST (no frame for %lu ms)", (unsigned long)cfg::link::NODE_LOST_MS);
        }
        if (s_link) s_link(on, now);
    }
}

bool send(uint8_t type, const void* payload, size_t len, bool qos1, uint16_t key, uint32_t now) {
    const qos::SendOptions o = qos1 ? qos::qos1(key, true) : qos::qos0();
    return s_qos.send(NODE_CENTRAL, type, payload, len, o, now);
}

bool central_online() { return s_central.online(); }
bool central_ever_seen() { return s_central.ever_seen(); }

void print_stats() {
    const qos::Stats& q = s_qos.stats();
    const radio::Stats r = radio::stats();
    LOGI(MOD, "tx %lu (mac fail %lu) rtx %lu acks rx/tx %lu/%lu dup %lu pending %u rx %lu (ring drop %lu, beacons %lu)",
         (unsigned long)q.tx_frames, (unsigned long)r.tx_fail_mac, (unsigned long)q.retransmits,
         (unsigned long)q.acks_rx, (unsigned long)q.acks_tx, (unsigned long)q.duplicates,
         s_qos.pending(NODE_CENTRAL), (unsigned long)r.rx_frames, (unsigned long)r.rx_dropped,
         (unsigned long)r.rx_anchor);
}

}  // namespace central_link
