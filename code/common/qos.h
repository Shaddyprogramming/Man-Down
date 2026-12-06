// =============================================================================
//  qos.h  -  QoS 1 over ESP-NOW: outbox, retries, ACK, de-duplication
//  (platform-neutral, used by all three boards)
// -----------------------------------------------------------------------------
//  Sender side
//    * QoS 1 frames carry FLAG_ACK_REQ and are kept in a per-peer outbox
//      (max cfg::qos::OUTBOX_PER_PEER entries).
//    * Retransmitted every RETRY_MS with FLAG_RETRANSMIT, up to
//      MAX_FAST_RETRIES times. Then:
//        - FALL / SOS / ALARM (proto::is_persistent): every SLOW_RETRY_MS
//          until ACK or until the application closes the event (cancel_key).
//        - anything else: given up (GaveUp callback).
//    * 'supersede': a newer frame replaces pending frames with the same
//      (peer, type, key) - e.g. ALARM R3 replaces a pending ALARM R2.
//
//  Receiver side
//    * Every ACK_REQ frame is answered with ACK, duplicates included,
//      but delivered to the application only once.
//    * Dedup key: (src, seq), last DEDUP_DEPTH seq values per source.
//    * Sender reboot detection: a fresh frame whose t_ms jumps back by more
//      than REBOOT_DETECT_MS, or a fresh HELLO, clears that source's history
//      (otherwise a rebooted node restarting its seq counter could be
//      silently dropped as a "duplicate").
//
//  Threading: NOT thread-safe. On ESP32 call every method from the single
//  comm/broker task; ESP-NOW callbacks only enqueue raw frames.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "protocol.h"

namespace qos {

// Transmit one raw frame to a node. Return false if the radio refused it
// (the outbox retry will cover QoS 1 frames).
using RawSendFn    = bool (*)(uint8_t dst_node, const uint8_t* frame, size_t len, void* ctx);
using AckedFn      = void (*)(uint8_t peer, uint8_t type, uint16_t seq, uint16_t key, void* ctx);
using GaveUpFn     = void (*)(uint8_t peer, uint8_t type, uint16_t seq, uint16_t key, void* ctx);
using PeerRebootFn = void (*)(uint8_t peer, void* ctx);

struct SendOptions {
    bool     qos1        = false;
    bool     supersede   = false;   // drop pending frames with same (peer, type, key)
    uint16_t key         = 0;       // event id (FALL/SOS/ALARM/NOTIFY...) or tag id (STATE)
    uint8_t  extra_flags = 0;       // e.g. proto::FLAG_RETAINED
};

inline SendOptions qos0() { return SendOptions{}; }
inline SendOptions qos1(uint16_t key = 0, bool supersede = false, uint8_t extra_flags = 0) {
    SendOptions o;
    o.qos1 = true;
    o.key = key;
    o.supersede = supersede;
    o.extra_flags = extra_flags;
    return o;
}

enum class RxVerdict : uint8_t {
    DELIVER,        // new frame: hand it to the application
    DUPLICATE,      // already delivered (ACK re-sent)
    ACK_CONSUMED,   // an ACK for one of our frames
    NOT_FOR_US,     // dst != self
    UNKNOWN_SRC,    // src not registered with add_peer()
    INVALID,        // bad magic / version / length
};

struct Stats {
    uint32_t tx_frames    = 0;
    uint32_t tx_fail      = 0;
    uint32_t retransmits  = 0;
    uint32_t acks_tx      = 0;
    uint32_t acks_rx      = 0;
    uint32_t duplicates   = 0;
    uint32_t invalid      = 0;
    uint32_t gave_up      = 0;
    uint32_t outbox_full  = 0;
    uint32_t superseded   = 0;
    uint32_t peer_reboots = 0;
};

class Engine {
public:
    static constexpr uint8_t MAX_PEERS = cfg::qos::MAX_PEERS;
    static constexpr uint8_t OUTBOX    = cfg::qos::OUTBOX_PER_PEER;
    static constexpr uint8_t DEDUP     = cfg::qos::DEDUP_DEPTH;

    // initial_seq: use a hardware random number so a rebooted node does not
    // reuse the seq values still in its peers' dedup history.
    void begin(uint8_t self_id, uint16_t initial_seq, RawSendFn send_fn, void* ctx);
    bool add_peer(uint8_t node_id);

    void set_acked_cb(AckedFn fn)       { acked_cb_ = fn; }
    void set_gave_up_cb(GaveUpFn fn)    { gave_up_cb_ = fn; }
    void set_reboot_cb(PeerRebootFn fn) { reboot_cb_ = fn; }

    // Build and transmit a frame. QoS 1 frames are queued for retries.
    // Returns false if the peer is unknown, the payload is too large or the
    // outbox is full of frames that may not be evicted.
    bool send(uint8_t dst, uint8_t type, const void* payload, size_t len,
              const SendOptions& opt, uint32_t now, uint16_t* seq_out = nullptr);

    // Validate an incoming frame, ACK it if requested, filter duplicates,
    // consume ACKs. 'hdr' is filled whenever the header parsed.
    RxVerdict on_receive(const uint8_t* frame, size_t len, uint32_t now, proto::MsgHeader& hdr);

    // Retransmissions. Call every few ms.
    void poll(uint32_t now);

    // Remove pending frames for a closed event. type 0 = any type.
    uint8_t cancel_key(uint8_t peer, uint16_t key, uint8_t type = 0);

    bool    has_pending(uint8_t peer, uint8_t type, uint16_t key) const;
    uint8_t pending(uint8_t peer) const;
    void    reset_dedup(uint8_t peer);

    const Stats& stats() const { return stats_; }
    uint8_t self() const { return self_; }

private:
    struct OutEntry {
        bool     used;
        bool     persistent;
        uint8_t  type;
        uint8_t  len;
        uint8_t  retries;
        uint16_t seq;
        uint16_t key;
        uint32_t next_ms;
        uint8_t  buf[proto::MAX_FRAME];
    };

    struct Peer {
        bool     used;
        uint8_t  id;
        bool     have_t;
        uint32_t last_fresh_t;
        uint8_t  dedup_count;
        uint8_t  dedup_head;
        uint16_t dedup[DEDUP];
        OutEntry out[OUTBOX];
    };

    Peer*       find_peer(uint8_t id);
    const Peer* find_peer(uint8_t id) const;
    OutEntry*   alloc_slot(Peer& p);
    bool        transmit(uint8_t dst, const uint8_t* buf, size_t len);
    void        send_ack(uint8_t dst, uint16_t acked_seq, uint8_t acked_type, uint32_t now);
    bool        dedup_seen(const Peer& p, uint16_t seq) const;
    void        dedup_push(Peer& p, uint16_t seq);

    uint8_t      self_     = 0;
    uint16_t     next_seq_ = 0;
    RawSendFn    send_fn_  = nullptr;
    void*        ctx_      = nullptr;
    AckedFn      acked_cb_   = nullptr;
    GaveUpFn     gave_up_cb_ = nullptr;
    PeerRebootFn reboot_cb_  = nullptr;
    Stats        stats_;
    Peer         peers_[MAX_PEERS] = {};
};

}  // namespace qos
