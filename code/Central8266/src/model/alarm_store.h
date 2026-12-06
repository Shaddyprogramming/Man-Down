// =============================================================================
//  alarm_store.h  -  What the receiver knows: alarms, tag states, last event
// -----------------------------------------------------------------------------
//  * up to MAX_ALARMS open alarms (ALARM messages, keyed by event id)
//  * one view per tag from STATE (online, level, active event, last seen)
//  * STATE is authoritative: alarms of a tag whose event is no longer the
//    tag's active_event are removed (so an alarm disappears only after the
//    central publishes R0, as the brief requires)
//  * the last event, shown for 5 s on a short press without an alarm
//  Pure logic, no Arduino calls (times are passed in).
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"
#include "protocol.h"

namespace store {

struct Alarm {
    bool     used = false;
    uint8_t  tag_id = 0;
    uint16_t event_id = 0;
    uint8_t  level = 0;
    uint8_t  reason = 0;          // cause | REASON_FLAG_*
    uint32_t t_origin = 0;        // local ms corresponding to age 0
    uint32_t t_rx = 0;            // last update
    bool     acked_local = false; // supervisor pressed "vin" here
    bool     resolve_sent = false;
    char     name[proto::NAME_LEN + 1] = {};
    char     zone[proto::ZONE_LEN + 1] = {};

    uint8_t cause() const { return reason & proto::REASON_CAUSE_MASK; }
    bool    acked() const { return acked_local || (reason & proto::REASON_FLAG_ACKED); }
    bool    escalated() const { return reason & proto::REASON_FLAG_ESCALATED; }
    bool    not_worn() const { return reason & proto::REASON_FLAG_NOT_WORN; }
};

struct TagView {
    uint8_t  id = 0;
    bool     known = false;       // a STATE arrived
    bool     online = false;
    bool     never_seen = false;
    uint8_t  level = 0;
    uint16_t active_event = 0;
    uint32_t t_last_seen = 0;     // local ms of the tag's last frame at the central
};

struct LastEvent {
    bool     valid = false;
    uint8_t  tag_id = 0;
    uint8_t  level = 0;
    uint8_t  cause = 0;
    uint32_t t_origin = 0;
};

class AlarmStore {
public:
    void begin();

    void on_alarm(const proto::PayloadAlarm& a, uint32_t now);
    void on_state(const proto::PayloadState& s, uint32_t now);

    Alarm*         top();                  // highest level, then most recent
    Alarm*         find(uint16_t event_id);
    const TagView* tag(uint8_t id) const;
    const TagView* first_tag() const { return &tags_[0]; }
    const LastEvent& last_event() const { return last_; }
    uint8_t        count() const;
    uint8_t        tags_online() const;

private:
    TagView* tag_mut(uint8_t id);
    Alarm*   alloc();

    Alarm     alarms_[cfg::rx::MAX_ALARMS];
    TagView   tags_[cfg::NUM_TAGS];
    LastEvent last_;
};

}  // namespace store
