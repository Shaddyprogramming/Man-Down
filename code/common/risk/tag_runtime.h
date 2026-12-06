// =============================================================================
//  tag_runtime.h  -  Everything the central knows about one tag
// =============================================================================
#pragma once

#include <stdint.h>

namespace risk {

struct TagRuntime {
    uint8_t     id = 0;
    const char* name = "";
    const char* home_zone = "";  // roster zone: shown with '?' when no anchor zone is known

    // ---- store zone (anchors, 0 = unknown)
    uint8_t  zone_now = 0;       // from the last heartbeat
    uint8_t  zone_event = 0;     // frozen in the FALL / SOS: the one the ALARM shows

    // ---- link (Last Will)
    bool     online = false;
    bool     ever_seen = false;
    uint32_t last_seen_ms = 0;

    // ---- last heartbeat
    bool     hb_valid = false;
    uint8_t  hb_state = 0;
    uint8_t  worn = 0;
    uint8_t  bpm = 0;
    uint16_t activity_mg = 0;

    // ---- open event (at most one per tag)
    bool     active = false;
    uint16_t event_id = 0;
    uint8_t  level = 0;          // proto::RiskLevel
    uint8_t  cause = 0;          // proto::AlarmReason (low nibble)
    uint8_t  flags = 0;          // REASON_FLAG_* (not worn, acked, escalated)
    uint32_t t_start = 0;        // event time, central clock
    uint32_t t_first_alarm = 0;  // escalation timer start
    bool     alarm_sent = false;
    bool     delivered = false;  // receiver ACKed the ALARM frame
    bool     notified = false;   // NOTIFY 1 sent to the tag
    bool     supervisor = false; // ALARM_ACK action 1 received

    // ---- immobility confirmation (15 s after FALL)
    bool     imm_active = false;
    uint32_t imm_t0 = 0;
    uint16_t imm_hb = 0;
    uint16_t imm_max_mg = 0;
    bool     imm_moved = false;

    // ---- "lost within 60 s after a fall"
    bool     have_last_fall = false;
    uint32_t last_fall_ms = 0;
    uint16_t last_fall_event = 0;
    uint8_t  last_fall_zone = 0;

    // ---- last STATE sent to the receiver
    bool     pub_valid = false;
    bool     pub_online = false;
    uint8_t  pub_level = 0;
    uint16_t pub_event = 0;
};

}  // namespace risk
