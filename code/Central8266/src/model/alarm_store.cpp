// =============================================================================
//  alarm_store.cpp
// =============================================================================
#include "alarm_store.h"

namespace store {

using namespace proto;

static constexpr uint16_t LAST_SEEN_NEVER = 0xFFFF;
static constexpr uint32_t MS_PER_S = 1000;

void AlarmStore::begin() {
    for (auto& a : alarms_) a = Alarm();
    for (size_t i = 0; i < cfg::NUM_TAGS; ++i) {
        tags_[i] = TagView();
        tags_[i].id = cfg::TAGS[i].id;
    }
    last_ = LastEvent();
}

TagView* AlarmStore::tag_mut(uint8_t id) {
    for (auto& t : tags_)
        if (t.id == id) return &t;
    return nullptr;
}

const TagView* AlarmStore::tag(uint8_t id) const {
    for (const auto& t : tags_)
        if (t.id == id) return &t;
    return nullptr;
}

Alarm* AlarmStore::find(uint16_t event_id) {
    for (auto& a : alarms_)
        if (a.used && a.event_id == event_id) return &a;
    return nullptr;
}

// Free slot, or replace the least important (lowest level, then oldest).
Alarm* AlarmStore::alloc() {
    Alarm* victim = nullptr;
    for (auto& a : alarms_) {
        if (!a.used) return &a;
        if (!victim || a.level < victim->level ||
            (a.level == victim->level && (int32_t)(a.t_rx - victim->t_rx) < 0))
            victim = &a;
    }
    return victim;
}

void AlarmStore::on_alarm(const PayloadAlarm& p, uint32_t now) {
    Alarm* a = find(p.event_id);
    if (!a) {
        a = alloc();
        *a = Alarm();
        a->used = true;
        a->tag_id = p.tag_id;
        a->event_id = p.event_id;
    }
    // Never step down within one event (a late retransmission of R2 after R3).
    if (p.level >= a->level) {
        a->level = p.level;
        a->reason = p.reason;
    } else {
        a->reason |= (p.reason & ~REASON_CAUSE_MASK);
    }
    a->t_origin = now - (uint32_t)p.age_s * MS_PER_S;
    a->t_rx = now;
    get_fixed_str(a->name, p.name, NAME_LEN);
    get_fixed_str(a->zone, p.zone, ZONE_LEN);

    last_.valid = true;
    last_.tag_id = a->tag_id;
    last_.level = a->level;
    last_.cause = a->cause();
    last_.t_origin = a->t_origin;
}

void AlarmStore::on_state(const PayloadState& s, uint32_t now) {
    TagView* t = tag_mut(s.tag_id);
    if (!t) return;
    t->known = true;
    t->online = s.online != 0;
    t->level = s.level;
    t->active_event = s.active_event;
    t->never_seen = s.last_seen_s == LAST_SEEN_NEVER;
    t->t_last_seen = t->never_seen ? now : now - (uint32_t)s.last_seen_s * MS_PER_S;

    // STATE is authoritative for which event of this tag is still open.
    for (auto& a : alarms_) {
        if (!a.used || a.tag_id != s.tag_id) continue;
        if (s.active_event == 0 || a.event_id != s.active_event) a.used = false;
    }
}

Alarm* AlarmStore::top() {
    Alarm* best = nullptr;
    for (auto& a : alarms_) {
        if (!a.used) continue;
        if (!best || a.level > best->level ||
            (a.level == best->level && (int32_t)(a.t_rx - best->t_rx) > 0))
            best = &a;
    }
    return best;
}

uint8_t AlarmStore::count() const {
    uint8_t n = 0;
    for (const auto& a : alarms_)
        if (a.used) ++n;
    return n;
}

uint8_t AlarmStore::tags_online() const {
    uint8_t n = 0;
    for (const auto& t : tags_)
        if (t.known && t.online) ++n;
    return n;
}

}  // namespace store
