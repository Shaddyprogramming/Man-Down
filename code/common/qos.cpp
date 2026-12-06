// =============================================================================
//  qos.cpp  -  QoS 1 engine (see qos.h). Platform-neutral.
// =============================================================================
#include "qos.h"

#include <string.h>

namespace qos {

using namespace proto;

static inline bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

void Engine::begin(uint8_t self_id, uint16_t initial_seq, RawSendFn send_fn, void* ctx) {
    self_     = self_id;
    next_seq_ = initial_seq;
    send_fn_  = send_fn;
    ctx_      = ctx;
    stats_    = Stats{};
    memset(peers_, 0, sizeof(peers_));
}

bool Engine::add_peer(uint8_t node_id) {
    if (find_peer(node_id)) return true;
    for (auto& p : peers_) {
        if (!p.used) {
            memset(&p, 0, sizeof(p));
            p.used = true;
            p.id   = node_id;
            return true;
        }
    }
    return false;
}

Engine::Peer* Engine::find_peer(uint8_t id) {
    for (auto& p : peers_)
        if (p.used && p.id == id) return &p;
    return nullptr;
}

const Engine::Peer* Engine::find_peer(uint8_t id) const {
    for (const auto& p : peers_)
        if (p.used && p.id == id) return &p;
    return nullptr;
}

bool Engine::transmit(uint8_t dst, const uint8_t* buf, size_t len) {
    const bool ok = send_fn_ && send_fn_(dst, buf, len, ctx_);
    stats_.tx_frames++;
    if (!ok) stats_.tx_fail++;
    return ok;
}

// Free slot, or evict the oldest non-persistent entry (lowest next_ms is a
// good-enough proxy for "oldest"). Persistent frames are never evicted.
Engine::OutEntry* Engine::alloc_slot(Peer& p) {
    for (auto& e : p.out)
        if (!e.used) return &e;
    OutEntry* victim = nullptr;
    for (auto& e : p.out) {
        if (e.persistent) continue;
        if (!victim || (int32_t)(e.next_ms - victim->next_ms) < 0) victim = &e;
    }
    if (victim) {
        stats_.gave_up++;
        if (gave_up_cb_) gave_up_cb_(p.id, victim->type, victim->seq, victim->key, ctx_);
        victim->used = false;
    }
    return victim;
}

bool Engine::send(uint8_t dst, uint8_t type, const void* payload, size_t len,
                  const SendOptions& opt, uint32_t now, uint16_t* seq_out) {
    if (len > MAX_PAYLOAD) return false;
    Peer* p = find_peer(dst);
    if (!p) return false;

    MsgHeader h;
    h.magic = MAGIC;
    h.ver   = VERSION;
    h.type  = type;
    h.src   = self_;
    h.dst   = dst;
    h.flags = (uint8_t)(opt.extra_flags & ~(FLAG_ACK_REQ | FLAG_RETRANSMIT));
    if (opt.qos1) h.flags |= FLAG_ACK_REQ;
    h.t_ms  = now;

    if (!opt.qos1) {
        h.seq = next_seq_++;
        if (seq_out) *seq_out = h.seq;
        uint8_t buf[MAX_FRAME];
        const size_t n = build_frame(buf, sizeof(buf), h, payload, len);
        return n && transmit(dst, buf, n);
    }

    if (opt.supersede) {
        for (auto& e : p->out) {
            if (e.used && e.type == type && e.key == opt.key) {
                e.used = false;
                stats_.superseded++;
            }
        }
    }

    OutEntry* e = alloc_slot(*p);
    if (!e) {
        stats_.outbox_full++;
        return false;
    }

    h.seq = next_seq_++;
    if (seq_out) *seq_out = h.seq;
    const size_t n = build_frame(e->buf, sizeof(e->buf), h, payload, len);
    if (!n) return false;

    e->used       = true;
    e->persistent = is_persistent(type);
    e->type       = type;
    e->len        = (uint8_t)n;
    e->retries    = 0;
    e->seq        = h.seq;
    e->key        = opt.key;
    e->next_ms    = now + cfg::qos::RETRY_MS;
    transmit(dst, e->buf, n);   // failure is covered by the retry
    return true;
}

void Engine::poll(uint32_t now) {
    for (auto& p : peers_) {
        if (!p.used) continue;
        for (auto& e : p.out) {
            if (!e.used || !time_reached(now, e.next_ms)) continue;

            if (e.retries < cfg::qos::MAX_FAST_RETRIES) {
                e.buf[5] |= FLAG_RETRANSMIT;        // header.flags
                transmit(p.id, e.buf, e.len);
                stats_.retransmits++;
                e.retries++;
                const bool last_fast = e.retries >= cfg::qos::MAX_FAST_RETRIES;
                e.next_ms = now + ((last_fast && e.persistent) ? cfg::qos::SLOW_RETRY_MS
                                                               : cfg::qos::RETRY_MS);
            } else if (e.persistent) {
                transmit(p.id, e.buf, e.len);
                stats_.retransmits++;
                e.next_ms = now + cfg::qos::SLOW_RETRY_MS;
            } else {
                e.used = false;
                stats_.gave_up++;
                if (gave_up_cb_) gave_up_cb_(p.id, e.type, e.seq, e.key, ctx_);
            }
        }
    }
}

void Engine::send_ack(uint8_t dst, uint16_t acked_seq, uint8_t acked_type, uint32_t now) {
    PayloadAck a;
    a.acked_seq  = acked_seq;
    a.acked_type = acked_type;
    MsgHeader h;
    h.magic = MAGIC;
    h.ver   = VERSION;
    h.type  = MSG_ACK;
    h.src   = self_;
    h.dst   = dst;
    h.flags = 0;
    h.seq   = next_seq_++;
    h.t_ms  = now;
    uint8_t buf[HEADER_SIZE + sizeof(PayloadAck)];
    const size_t n = build_frame(buf, sizeof(buf), h, &a, sizeof(a));
    if (n) {
        transmit(dst, buf, n);
        stats_.acks_tx++;
    }
}

bool Engine::dedup_seen(const Peer& p, uint16_t seq) const {
    for (uint8_t i = 0; i < p.dedup_count; ++i)
        if (p.dedup[i] == seq) return true;
    return false;
}

void Engine::dedup_push(Peer& p, uint16_t seq) {
    p.dedup[p.dedup_head] = seq;
    p.dedup_head = (uint8_t)((p.dedup_head + 1) % DEDUP);
    if (p.dedup_count < DEDUP) p.dedup_count++;
}

void Engine::reset_dedup(uint8_t peer) {
    Peer* p = find_peer(peer);
    if (!p) return;
    p->dedup_count = 0;
    p->dedup_head  = 0;
}

RxVerdict Engine::on_receive(const uint8_t* frame, size_t len, uint32_t now, MsgHeader& hdr) {
    if (parse_header(frame, len, hdr) != PARSE_OK) {
        stats_.invalid++;
        return RxVerdict::INVALID;
    }
    if (hdr.dst != self_) return RxVerdict::NOT_FOR_US;
    Peer* p = find_peer(hdr.src);
    if (!p) return RxVerdict::UNKNOWN_SRC;

    // ---- sender reboot detection (fresh frames only: retransmissions
    //      legitimately carry an older t_ms)
    if (!(hdr.flags & FLAG_RETRANSMIT)) {
        const bool rebooted_t = p->have_t &&
            (int32_t)(hdr.t_ms - p->last_fresh_t) < -(int32_t)cfg::qos::REBOOT_DETECT_MS;
        const bool hello = hdr.type == MSG_HELLO;
        if (rebooted_t || hello) {
            if (p->have_t || p->dedup_count) {
                p->dedup_count = 0;
                p->dedup_head  = 0;
                stats_.peer_reboots++;
                if (reboot_cb_) reboot_cb_(p->id, ctx_);
            }
        }
        p->last_fresh_t = hdr.t_ms;
        p->have_t = true;
    }

    // ---- ACK for one of our frames
    if (hdr.type == MSG_ACK) {
        PayloadAck a;
        read_payload(frame, len, a);
        stats_.acks_rx++;
        for (auto& e : p->out) {
            if (e.used && e.seq == a.acked_seq) {
                e.used = false;
                if (acked_cb_) acked_cb_(p->id, e.type, e.seq, e.key, ctx_);
                break;
            }
        }
        return RxVerdict::ACK_CONSUMED;
    }

    // ---- QoS 1: always ACK, deliver once
    if (hdr.flags & FLAG_ACK_REQ) {
        send_ack(hdr.src, hdr.seq, hdr.type, now);
        if (dedup_seen(*p, hdr.seq)) {
            stats_.duplicates++;
            return RxVerdict::DUPLICATE;
        }
        dedup_push(*p, hdr.seq);
    }
    return RxVerdict::DELIVER;
}

uint8_t Engine::cancel_key(uint8_t peer, uint16_t key, uint8_t type) {
    Peer* p = find_peer(peer);
    if (!p) return 0;
    uint8_t n = 0;
    for (auto& e : p->out) {
        if (e.used && e.key == key && (type == 0 || e.type == type)) {
            e.used = false;
            ++n;
        }
    }
    return n;
}

bool Engine::has_pending(uint8_t peer, uint8_t type, uint16_t key) const {
    const Peer* p = find_peer(peer);
    if (!p) return false;
    for (const auto& e : p->out)
        if (e.used && e.type == type && e.key == key) return true;
    return false;
}

uint8_t Engine::pending(uint8_t peer) const {
    const Peer* p = find_peer(peer);
    if (!p) return 0;
    uint8_t n = 0;
    for (const auto& e : p->out)
        if (e.used) ++n;
    return n;
}

}  // namespace qos
