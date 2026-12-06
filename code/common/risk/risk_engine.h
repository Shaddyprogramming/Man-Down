// =============================================================================
//  risk_engine.h  -  Event state machine per tag, levels R0..R3, escalation
// -----------------------------------------------------------------------------
//  Level           Condition                                   Central does
//  R0 normal       no alarm, tag online                        HB, STATE on change
//  R1 info         CANCEL by the worker, or bracelet not worn  log only, receiver silent
//  R2 warning      FALL received, person moves                 ALARM R2 at once,
//                                                              NOTIFY 1 when the receiver
//                                                              confirms reception
//  R3 critical     FALL + 15 s immobility, SOS, or tag lost    ALARM R3 (SOS: R3 at once)
//                  within 60 s after a fall / during an alarm
//
//  Immobility: after FALL a 15 s window; if activity_mg of every HB in it
//  stays below 30 mg (and enough HBs arrived) -> R3, ALARM re-sent.
//  Escalation: no ALARM_ACK(vin) within 30 s of the first ALARM -> ALARM with
//  REASON_FLAG_ESCALATED, "ESCALADARE" in the log.
//  ALARM_ACK 1 -> NOTIFY 2 to the tag. ALARM_ACK 2 -> close, NOTIFY 3, R0.
//  SCREAM: alone -> R1 info "Tipat" (shown, no escalation, no NOTIFY, closes by
//  itself after SCREAM_INFO_MS); for an open R2/R3 event (fall, SOS) -> R3.
//
//  Zone: the ALARM carries the zone the bracelet measured before the impact
//  (FALL.zone) or at the press (SOS.zone). Unknown -> the roster zone + '?'.
//
//  Pure logic: no RTOS, no radio. Side effects go through RiskIo.
//  Lives in common/ because two firmwares run it: the ESP32 central and the
//  ESP8266 receiver built as central (receptor env receptor_central).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "protocol.h"
#include "tag_runtime.h"

namespace risk {

struct RiskIo {
    void (*send_alarm)(const proto::PayloadAlarm& a, bool retained);
    void (*send_state)(const proto::PayloadState& s, bool retained);
    void (*send_notify)(uint8_t tag, const proto::PayloadNotify& n, bool retained);
    void (*cancel_alarm)(uint16_t event_id);     // stop retrying a closed ALARM
    void (*log)(uint8_t tag, uint16_t event_id, const char* type, uint8_t level, uint8_t p_fall,
                uint16_t peak_mg, uint8_t worn, uint8_t bpm, const char* note);
    void (*log_hb)(const TagRuntime& t, int8_t rssi, uint32_t now);
    void (*expect_imu)(uint8_t tag, uint16_t event_id);
    void (*persist)(const TagRuntime& t);        // mirror the open event to NVS
};

class RiskEngine {
public:
    void begin(const RiskIo& io, uint32_t now);

    // Restore an open event saved before a reset (watchdog, power).
    void restore(uint8_t tag, uint16_t event_id, uint8_t level, uint8_t cause, uint8_t flags,
                 bool supervisor, bool delivered, uint8_t zone, uint32_t age_ms, uint32_t now);

    void on_hb(uint8_t tag, const proto::PayloadHbTag& hb, int8_t rssi, uint32_t now);
    void on_fall(uint8_t tag, const proto::PayloadFall& f, uint32_t t_event, uint32_t now);
    void on_cancel(uint8_t tag, const proto::PayloadCancel& c, uint32_t now);
    void on_sos(uint8_t tag, const proto::PayloadSos& s, uint32_t now);
    void on_scream(uint8_t tag, const proto::PayloadScream& s, uint32_t now);
    void on_alarm_ack(const proto::PayloadAlarmAck& a, uint32_t now);
    void on_alarm_delivered(uint16_t event_id, uint32_t now);
    void on_tag_link(uint8_t tag, bool online, uint32_t now);
    void on_receiver_link(bool online, uint32_t now);
    void on_receiver_hello(uint32_t now);
    void on_tag_hello(uint8_t tag, uint32_t now);
    void tick(uint32_t now);

    const TagRuntime* tag(uint8_t id) const;
    TagRuntime*       tag_at(size_t i) { return i < cfg::NUM_TAGS ? &tags_[i] : nullptr; }
    uint8_t           effective_level(const TagRuntime& t) const;

private:
    TagRuntime* find(uint8_t id);
    TagRuntime* find_by_event(uint16_t event_id);

    void start_event(TagRuntime& t, uint16_t event_id, uint8_t level, uint8_t cause, uint8_t zone,
                     uint32_t t_event, uint32_t now);
    void close_event(TagRuntime& t, uint32_t now);
    void raise(TagRuntime& t, uint8_t level, uint8_t cause, const char* why, uint32_t now);
    void send_alarm(TagRuntime& t, uint32_t now, bool retained = false);
    void publish_state(TagRuntime& t, uint32_t now, bool force = false);
    void replay_retained(uint32_t now);
    void check_immobility(TagRuntime& t, uint32_t now);
    void check_escalation(TagRuntime& t, uint32_t now);

    RiskIo     io_{};
    TagRuntime tags_[cfg::NUM_TAGS];
    uint32_t   boot_ms_ = 0;
    bool       rx_online_ = false;
};

const char* cause_text(uint8_t cause);

// Text for ALARM.zone: anchor zone name, else "<roster zone>?" (not measured).
void alarm_zone_text(const TagRuntime& t, char* out, size_t len);

}  // namespace risk
