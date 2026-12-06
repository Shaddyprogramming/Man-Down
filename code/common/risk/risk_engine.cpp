// =============================================================================
//  risk_engine.cpp
// =============================================================================
#include "risk_engine.h"

#include <stdio.h>

#include "log.h"
#include "node_directory.h"

namespace risk {

using namespace proto;
namespace cc = cfg::central;
static const char* MOD = "RISK";

static constexpr uint16_t LAST_SEEN_NEVER = 0xFFFF;
static constexpr uint16_t LAST_SEEN_MAX   = 0xFFFE;

const char* cause_text(uint8_t cause) {
    switch (cause & REASON_CAUSE_MASK) {
        case REASON_FALL:     return "cadere";
        case REASON_IMMOBILE: return "imobil";
        case REASON_SOS:      return "SOS";
        case REASON_TAG_LOST: return "bratara pierduta";
        case REASON_SCREAM:   return "tipat";
        default:              return "-";
    }
}

void alarm_zone_text(const TagRuntime& t, char* out, size_t len) {
    if (!len) return;
    const char* z = nodes::zone_name(t.zone_event);
    if (z) snprintf(out, len, "%s", z);
    else snprintf(out, len, "%s?", t.home_zone);
}

static const char* zone_or_dash(uint8_t zone) {
    const char* z = nodes::zone_name(zone);
    return z ? z : "?";
}

// ---------------------------------------------------------------- lookup
TagRuntime* RiskEngine::find(uint8_t id) {
    for (auto& t : tags_)
        if (t.id == id) return &t;
    return nullptr;
}

const TagRuntime* RiskEngine::tag(uint8_t id) const {
    for (const auto& t : tags_)
        if (t.id == id) return &t;
    return nullptr;
}

TagRuntime* RiskEngine::find_by_event(uint16_t event_id) {
    for (auto& t : tags_)
        if (t.active && t.event_id == event_id) return &t;
    return nullptr;
}

uint8_t RiskEngine::effective_level(const TagRuntime& t) const {
    if (t.active) return t.level;
    if (t.online && t.hb_valid && !t.worn) return R1_INFO;   // bracelet not worn
    return R0_NORMAL;
}

// ---------------------------------------------------------------- setup
void RiskEngine::begin(const RiskIo& io, uint32_t now) {
    io_ = io;
    boot_ms_ = now;
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i) {
        tags_[i] = TagRuntime();
        tags_[i].id = cfg::TAGS[i].id;
        tags_[i].name = cfg::TAGS[i].name;
        tags_[i].home_zone = cfg::TAGS[i].zone;
    }
}

void RiskEngine::restore(uint8_t tag, uint16_t event_id, uint8_t level, uint8_t cause, uint8_t flags,
                         bool supervisor, bool delivered, uint8_t zone, uint32_t age_ms, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    start_event(*t, event_id, level, cause, zone, now - age_ms, now);
    t->flags = flags;
    t->supervisor = supervisor;
    t->delivered = delivered;
    t->notified = delivered;
    t->alarm_sent = true;          // escalation timer restarts from now
    if (level == R2_WARNING && (cause & REASON_CAUSE_MASK) == REASON_FALL) {
        t->imm_active = true;      // re-check immobility with fresh heartbeats
        t->imm_t0 = now;
    }
    LOGW(MOD, "restored open event %u of TAG%u after reset: R%u %s", event_id, tag, level,
         cause_text(cause));
    io_.log(tag, event_id, "RESTORE", level, 0, 0, 0, 0, cause_text(cause));
}

// ---------------------------------------------------------------- event lifecycle
void RiskEngine::start_event(TagRuntime& t, uint16_t event_id, uint8_t level, uint8_t cause,
                             uint8_t zone, uint32_t t_event, uint32_t now) {
    t.active = true;
    t.event_id = event_id;
    t.level = level;
    t.cause = cause;
    t.zone_event = zone;
    t.flags = 0;
    t.t_start = t_event;
    t.t_first_alarm = now;
    t.alarm_sent = false;
    t.delivered = false;
    t.notified = false;
    t.supervisor = false;
    t.imm_active = false;
}

void RiskEngine::close_event(TagRuntime& t, uint32_t now) {
    io_.cancel_alarm(t.event_id);
    t.active = false;
    t.imm_active = false;
    t.flags = 0;
    t.level = R0_NORMAL;
    io_.persist(t);
    publish_state(t, now);
}

void RiskEngine::raise(TagRuntime& t, uint8_t level, uint8_t cause, const char* why, uint32_t now) {
    if (!t.active || level <= t.level) return;
    LOGW(MOD, "TAG%u event %u: R%u -> R%u (%s)", t.id, t.event_id, t.level, level, why);
    t.level = level;
    t.cause = cause;
    send_alarm(t, now);
    publish_state(t, now);
    io_.persist(t);
}

void RiskEngine::send_alarm(TagRuntime& t, uint32_t now, bool retained) {
    PayloadAlarm a;
    a.tag_id = t.id;
    a.event_id = t.event_id;
    a.level = t.level;
    a.reason = (uint8_t)((t.cause & REASON_CAUSE_MASK) | t.flags);
    const uint32_t age = (now - t.t_start) / 1000;
    a.age_s = (uint16_t)(age > 0xFFFF ? 0xFFFF : age);
    put_fixed_str(a.name, NAME_LEN, t.name);
    char zone[ZONE_LEN + 2];
    alarm_zone_text(t, zone, sizeof(zone));
    put_fixed_str(a.zone, ZONE_LEN, zone);   // cut to 12 characters on air
    io_.send_alarm(a, retained);

    if (!t.alarm_sent) {
        t.alarm_sent = true;
        t.t_first_alarm = now;
    }
    if (!retained) {
        char note[48];
        snprintf(note, sizeof(note), "%s%s%s%s", cause_text(t.cause),
                 (t.flags & REASON_FLAG_NOT_WORN) ? " +nepurtata" : "",
                 (t.flags & REASON_FLAG_ACKED) ? " +confirmat" : "",
                 (t.flags & REASON_FLAG_ESCALATED) ? " +escaladat" : "");
        io_.log(t.id, t.event_id, "ALARM", t.level, 0, 0, t.worn, t.bpm, note);
    }
}

void RiskEngine::publish_state(TagRuntime& t, uint32_t now, bool force) {
    // A tag never heard since boot is not reported until the Last Will delay
    // has passed (avoids "TAG1 PIERDUT" flashing for 1 s at every boot).
    if (!t.ever_seen && !t.active && (uint32_t)(now - boot_ms_) < cfg::link::NODE_LOST_MS) return;

    const bool     online = t.online;
    const uint8_t  level = effective_level(t);
    const uint16_t ev = t.active ? t.event_id : 0;
    if (!force && t.pub_valid && online == t.pub_online && level == t.pub_level && ev == t.pub_event) return;

    PayloadState s;
    s.tag_id = t.id;
    s.online = online ? 1 : 0;
    s.level = level;
    s.active_event = ev;
    if (!t.ever_seen) {
        s.last_seen_s = LAST_SEEN_NEVER;
    } else {
        const uint32_t ago = (now - t.last_seen_ms) / 1000;
        s.last_seen_s = (uint16_t)(ago > LAST_SEEN_MAX ? LAST_SEEN_MAX : ago);
    }
    io_.send_state(s, force);
    t.pub_valid = true;
    t.pub_online = online;
    t.pub_level = level;
    t.pub_event = ev;
    LOGI(MOD, "STATE TAG%u online=%u R%u event=%u%s", t.id, s.online, level, ev, force ? " (retained)" : "");
}

void RiskEngine::replay_retained(uint32_t now) {
    for (auto& t : tags_) {
        if (t.active) send_alarm(t, now, true);
        publish_state(t, now, true);
    }
}

// ---------------------------------------------------------------- inputs
void RiskEngine::on_hb(uint8_t tag, const PayloadHbTag& hb, int8_t rssi, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    const bool worn_changed = t->hb_valid && t->worn != hb.worn;
    t->hb_valid = true;
    t->hb_state = hb.state;
    t->worn = hb.worn;
    t->bpm = hb.bpm;
    t->activity_mg = hb.activity_mg;
    if (hb.zone != t->zone_now)
        LOGI(MOD, "TAG%u zone %s -> %s", tag, zone_or_dash(t->zone_now), zone_or_dash(hb.zone));
    t->zone_now = hb.zone;
    t->last_seen_ms = now;
    t->ever_seen = true;

    if (t->imm_active) {
        t->imm_hb++;
        if (hb.activity_mg > t->imm_max_mg) t->imm_max_mg = hb.activity_mg;
        if (hb.activity_mg >= cc::IMMOBILITY_MAX_MG) t->imm_moved = true;
    }
    io_.log_hb(*t, rssi, now);

    if (worn_changed) {
        io_.log(t->id, t->active ? t->event_id : 0, hb.worn ? "PURTAT" : "NEPURTAT",
                hb.worn ? R0_NORMAL : R1_INFO, 0, 0, hb.worn, hb.bpm, "");
        publish_state(*t, now);
    }
}

void RiskEngine::on_fall(uint8_t tag, const PayloadFall& f, uint32_t t_event, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    if (t->active && t->event_id == f.event_id) {
        LOGW(MOD, "FALL %u of TAG%u already open, ignored", f.event_id, tag);
        return;
    }
    if (t->active) {
        LOGW(MOD, "TAG%u new FALL %u while event %u is open: replacing it", tag, f.event_id, t->event_id);
        io_.cancel_alarm(t->event_id);
    }

    char note[48];
    snprintf(note, sizeof(note), "zona %s%s", zone_or_dash(f.zone), f.worn ? "" : "; worn=0: bratara cazuta?");
    io_.log(tag, f.event_id, "FALL", R2_WARNING, f.p_fall, f.peak_mg, f.worn, t->bpm, note);
    start_event(*t, f.event_id, R2_WARNING, REASON_FALL, f.zone, t_event, now);
    if (!f.worn) t->flags |= REASON_FLAG_NOT_WORN;

    t->imm_active = true;
    t->imm_t0 = now;
    t->imm_hb = 0;
    t->imm_max_mg = 0;
    t->imm_moved = false;

    t->have_last_fall = true;
    t->last_fall_ms = now;
    t->last_fall_event = f.event_id;
    t->last_fall_zone = f.zone;

    LOGI(MOD, "TAG%u FALL event %u (p=%u peak=%u mg worn=%u zone %s, %lu ms old): ALARM R2, immobility check %lu s",
         tag, f.event_id, f.p_fall, f.peak_mg, f.worn, zone_or_dash(f.zone), (unsigned long)(now - t_event),
         (unsigned long)(cc::IMMOBILITY_WINDOW_MS / 1000));
    io_.expect_imu(tag, f.event_id);
    send_alarm(*t, now);
    publish_state(*t, now);
    io_.persist(*t);
}

void RiskEngine::on_cancel(uint8_t tag, const PayloadCancel& c, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    char note[32];
    snprintf(note, sizeof(note), "anulat dupa %u ms", c.delay_ms);
    io_.log(tag, c.event_id, "CANCEL", R1_INFO, 0, 0, t->worn, t->bpm, note);
    LOGI(MOD, "TAG%u cancelled event %u after %u ms (R1, receiver stays silent)", tag, c.event_id, c.delay_ms);
    if (t->active && t->event_id == c.event_id) close_event(*t, now);   // defensive
}

void RiskEngine::on_sos(uint8_t tag, const PayloadSos& s, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    // Old bracelet firmware sends no zone: fall back to the last heartbeat.
    const uint8_t zone = s.zone != ZONE_UNKNOWN ? s.zone : t->zone_now;
    char note[24];
    snprintf(note, sizeof(note), "zona %s", zone_or_dash(zone));
    io_.log(tag, s.event_id, "SOS", R3_CRITICAL, 0, 0, t->worn, t->bpm, note);
    if (t->active && t->event_id == s.event_id) {
        if (t->zone_event == ZONE_UNKNOWN) t->zone_event = zone;   // keep the zone of the fall
        raise(*t, R3_CRITICAL, REASON_SOS, "SOS", now);
        return;
    }
    if (t->active) io_.cancel_alarm(t->event_id);
    start_event(*t, s.event_id, R3_CRITICAL, REASON_SOS, zone, now, now);
    LOGW(MOD, "TAG%u SOS event %u: ALARM R3", tag, s.event_id);
    send_alarm(*t, now);
    publish_state(*t, now);
    io_.persist(*t);
}

void RiskEngine::on_scream(uint8_t tag, const PayloadScream& s, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    const uint8_t zone = s.zone != ZONE_UNKNOWN ? s.zone : t->zone_now;
    char note[32];
    snprintf(note, sizeof(note), "p=%.2f zona %s", s.p_scream / 255.0, zone_or_dash(zone));
    io_.log(tag, s.event_id, "TIPAT", (t->active && t->level >= R2_WARNING) ? R3_CRITICAL : R1_INFO, s.p_scream, 0,
            t->worn, t->bpm, note);
    if (t->active && t->level >= R2_WARNING) {   // fall + scream (or SOS + scream): R3
        if (t->zone_event == ZONE_UNKNOWN) t->zone_event = zone;
        raise(*t, R3_CRITICAL, REASON_SCREAM, "scream with the fall", now);
        return;
    }
    if (t->active) io_.cancel_alarm(t->event_id);   // an earlier scream (R1): this one replaces it
    start_event(*t, s.event_id, R1_INFO, REASON_SCREAM, zone, now, now);
    LOGW(MOD, "TAG%u SCREAM event %u (p=%.2f): R1 info for %lu s", tag, s.event_id, s.p_scream / 255.0,
         (unsigned long)(cc::SCREAM_INFO_MS / 1000));
    send_alarm(*t, now);
    publish_state(*t, now);
    io_.persist(*t);
}

void RiskEngine::on_alarm_ack(const PayloadAlarmAck& a, uint32_t now) {
    TagRuntime* t = find_by_event(a.event_id);
    if (!t) {
        LOGW(MOD, "ALARM_ACK %u for event %u that is not open", a.action, a.event_id);
        // Make sure the receiver drops whatever it still shows.
        for (auto& x : tags_) publish_state(x, now, true);
        return;
    }
    if (a.action == ACTION_COMING) {
        if (t->supervisor) return;
        t->supervisor = true;
        t->flags |= REASON_FLAG_ACKED;
        io_.log(t->id, t->event_id, "ACK", t->level, 0, 0, t->worn, t->bpm, "vin");
        LOGI(MOD, "supervisor coming for TAG%u event %u: NOTIFY 2", t->id, t->event_id);
        io_.send_notify(t->id, PayloadNotify{t->event_id, NOTIFY_SUPERVISOR}, false);
        io_.persist(*t);
    } else if (a.action == ACTION_RESOLVED) {
        io_.log(t->id, t->event_id, "ACK", t->level, 0, 0, t->worn, t->bpm, "rezolvat");
        LOGI(MOD, "TAG%u event %u resolved: NOTIFY 3, back to R0", t->id, t->event_id);
        io_.send_notify(t->id, PayloadNotify{t->event_id, NOTIFY_RESOLVED}, false);
        close_event(*t, now);
    }
}

void RiskEngine::on_alarm_delivered(uint16_t event_id, uint32_t now) {
    TagRuntime* t = find_by_event(event_id);
    if (!t) return;
    t->delivered = true;
    if (!t->notified && t->level >= R2_WARNING) {   // R1 info: the bracelet is not in an alarm
        t->notified = true;
        LOGI(MOD, "receiver got ALARM %u: NOTIFY 1 to TAG%u", event_id, t->id);
        io_.send_notify(t->id, PayloadNotify{t->event_id, NOTIFY_ANNOUNCED}, false);
    }
    (void)now;
}

void RiskEngine::on_tag_link(uint8_t tag, bool online, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t || t->online == online) return;
    t->online = online;

    if (online) {
        t->ever_seen = true;
        t->last_seen_ms = now;
        io_.log(tag, t->active ? t->event_id : 0, "BACK", effective_level(*t), 0, 0, t->worn, t->bpm, "");
        publish_state(*t, now);
        return;
    }

    io_.log(tag, t->active ? t->event_id : 0, "LOST", effective_level(*t), 0, 0, t->worn, t->bpm,
            "fara semnal 5 s");
    const bool after_fall = t->have_last_fall && (uint32_t)(now - t->last_fall_ms) <= cc::LOST_AFTER_FALL_MS;
    if (t->active) {
        raise(*t, R3_CRITICAL, REASON_TAG_LOST, "tag lost during an alarm", now);
    } else if (after_fall) {
        LOGW(MOD, "TAG%u lost %lu s after fall %u: reopening as R3", tag,
             (unsigned long)((now - t->last_fall_ms) / 1000), t->last_fall_event);
        start_event(*t, t->last_fall_event, R3_CRITICAL, REASON_TAG_LOST, t->last_fall_zone, now, now);
        send_alarm(*t, now);
        io_.persist(*t);
    }
    publish_state(*t, now);
}

void RiskEngine::on_receiver_link(bool online, uint32_t now) {
    if (online == rx_online_) return;
    rx_online_ = online;
    io_.log(0, 0, online ? "RX_BACK" : "RX_LOST", 0, 0, 0, 0, 0, "receptor");
    if (online) replay_retained(now);
}

void RiskEngine::on_receiver_hello(uint32_t now) {
    LOGI(MOD, "receiver HELLO: replaying retained STATE / ALARM");
    replay_retained(now);
}

void RiskEngine::on_tag_hello(uint8_t tag, uint32_t now) {
    TagRuntime* t = find(tag);
    if (!t) return;
    t->ever_seen = true;
    t->last_seen_ms = now;
    if (!t->active) return;
    const uint8_t status = t->supervisor ? NOTIFY_SUPERVISOR : NOTIFY_ANNOUNCED;
    LOGI(MOD, "TAG%u rebooted during event %u: NOTIFY %u (retained)", tag, t->event_id, status);
    io_.send_notify(tag, PayloadNotify{t->event_id, status}, true);
}

// ---------------------------------------------------------------- timers
void RiskEngine::check_immobility(TagRuntime& t, uint32_t now) {
    if (!t.imm_active || (uint32_t)(now - t.imm_t0) < cc::IMMOBILITY_WINDOW_MS) return;
    t.imm_active = false;
    if (!t.active) return;
    if (!t.imm_moved && t.imm_hb >= cc::IMMOBILITY_MIN_HB) {
        char why[40];
        snprintf(why, sizeof(why), "immobile %lu s, max %u mg",
                 (unsigned long)(cc::IMMOBILITY_WINDOW_MS / 1000), t.imm_max_mg);
        raise(t, R3_CRITICAL, REASON_IMMOBILE, why, now);
    } else if (t.imm_moved) {
        LOGI(MOD, "TAG%u moves after the fall (max %u mg): stays R%u", t.id, t.imm_max_mg, t.level);
    } else {
        LOGW(MOD, "TAG%u only %u HB in the immobility window: no decision", t.id, t.imm_hb);
    }
}

void RiskEngine::check_escalation(TagRuntime& t, uint32_t now) {
    if (t.active && t.level < R2_WARNING) {   // R1 info (scream alone): never escalates, closes by itself
        if (t.cause == REASON_SCREAM && (uint32_t)(now - t.t_start) >= cc::SCREAM_INFO_MS) {
            LOGI(MOD, "TAG%u scream info %u expired", t.id, t.event_id);
            close_event(t, now);
        }
        return;
    }
    if (!t.active || !t.alarm_sent || t.supervisor || (t.flags & REASON_FLAG_ESCALATED)) return;
    if ((uint32_t)(now - t.t_first_alarm) < cc::ESCALATION_MS) return;
    t.flags |= REASON_FLAG_ESCALATED;
    LOGW(MOD, "ESCALADARE: TAG%u event %u not confirmed in %lu s", t.id, t.event_id,
         (unsigned long)(cc::ESCALATION_MS / 1000));
    io_.log(t.id, t.event_id, "ESCALADARE", t.level, 0, 0, t.worn, t.bpm, "fara ALARM_ACK");
    send_alarm(t, now);
    io_.persist(t);
}

void RiskEngine::tick(uint32_t now) {
    for (auto& t : tags_) {
        check_immobility(t, now);
        check_escalation(t, now);
        publish_state(t, now);
    }
}

}  // namespace risk
