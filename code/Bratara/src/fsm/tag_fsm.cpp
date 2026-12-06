// =============================================================================
//  tag_fsm.cpp
// =============================================================================
#include "tag_fsm.h"

#include "config.h"
#include "log.h"

namespace tag {

using namespace proto;
namespace ct = cfg::tag;
static const char* MOD = "FSM";

const char* TagFsm::state_name(TagState s) {
    switch (s) {
        case TAG_IDLE:          return "IDLE";
        case TAG_CANCEL_WINDOW: return "CANCEL_WINDOW";
        case TAG_ALERT_SENT:    return "ALERT_SENT";
        case TAG_ALERT_ACKED:   return "ALERT_ACKED";
        case TAG_STREAM:        return "STREAM";
    }
    return "?";
}

void TagFsm::begin(const FsmIo& io, bool stream_mode, uint32_t now) {
    io_ = io;
    state_ = TAG_IDLE;
    enter(stream_mode ? TAG_STREAM : TAG_IDLE, now);
}

void TagFsm::refresh_outputs() {
    switch (state_) {
        case TAG_IDLE:
            io_.set_led(central_online_ ? ct::LED_IDLE : ct::LED_CENTRAL_LOST);
            io_.set_buzzer(ct::BUZ_OFF);
            break;
        case TAG_CANCEL_WINDOW:
            io_.set_led(ct::LED_CANCEL_WINDOW);
            io_.set_buzzer(ct::BUZ_CANCEL_WINDOW);
            break;
        case TAG_ALERT_SENT:
            io_.set_led(ct::LED_ALERT_SENT);
            io_.set_buzzer(ct::BUZ_ALERT_SENT);
            break;
        case TAG_ALERT_ACKED:
            io_.set_led(supervisor_coming_ ? ct::LED_SUPERVISOR : ct::LED_ALERT_ACKED);
            io_.set_buzzer(ct::BUZ_LOCATOR);   // helps rescuers find the worker
            break;
        case TAG_STREAM:
            io_.set_led(ct::LED_STREAM);
            io_.set_buzzer(ct::BUZ_OFF);
            break;
    }
}

void TagFsm::enter(TagState s, uint32_t now) {
    if (s != state_) LOGI(MOD, "%s -> %s (event %u)", state_name(state_), state_name(s), event_id_);
    state_ = s;
    t_state_ = now;
    if (s == TAG_IDLE) supervisor_coming_ = false;
    refresh_outputs();
}

void TagFsm::on_fall_detected(uint8_t p_fall, uint16_t peak_mg, uint32_t now) {
    if (state_ != TAG_IDLE) return;   // only one event at a time
    event_id_ = io_.new_event_id();
    p_fall_   = p_fall;
    peak_mg_  = peak_mg;
    t_detect_ = now;
    // People often scream as they fall, i.e. just BEFORE the fall is detected.
    scream_also_ = have_scream_ && (uint32_t)(now - t_scream_) <= ct::SCREAM_WITH_FALL_MS;
    if (scream_also_) LOGI(MOD, "a scream %lu ms before this fall: it goes out as R3", (unsigned long)(now - t_scream_));
    // Freeze the zone NOW: on the floor the body blocks the anchors and the
    // tracker could drift to another zone during the 10 s cancel window.
    zone_     = io_.zone_before_impact(now);
    LOGI(MOD, "fall: event %u p=%u peak=%u mg zone %u, cancel window %lu s", event_id_, p_fall, peak_mg,
         zone_, (unsigned long)(ct::CANCEL_WINDOW_MS / 1000));
    enter(TAG_CANCEL_WINDOW, now);
    io_.buzz(ct::BUZ_ALARM_START);
}

void TagFsm::on_scream_detected(uint8_t p_scream, uint32_t now) {
    p_scream_ = p_scream;
    have_scream_ = true;
    t_scream_ = now;
    switch (state_) {
        case TAG_IDLE:
            // Alone a scream is only information (R1): sent at once, no cancel
            // window, no beeping. If a fall follows, the fall carries it (R3).
            event_id_ = io_.new_event_id();
            zone_ = io_.zone_now();
            LOGI(MOD, "scream: event %u p=%u zone %u -> R1 info", event_id_, p_scream, zone_);
            send_scream();
            break;
        case TAG_CANCEL_WINDOW:
            if (!scream_also_) {
                scream_also_ = true;
                LOGI(MOD, "scream during the fall's cancel window: sent with the FALL (R3)");
            }
            break;
        case TAG_ALERT_SENT:
        case TAG_ALERT_ACKED:
            LOGI(MOD, "scream during event %u: SCREAM sent (central raises it to R3)", event_id_);
            send_scream();
            break;
        default:
            break;   // STREAM
    }
}

void TagFsm::send_scream() {
    PayloadScream s{event_id_, p_scream_, zone_};
    if (!io_.send(MSG_SCREAM, &s, sizeof(s), true, event_id_)) LOGE(MOD, "SCREAM not queued");
}

void TagFsm::send_sos(uint32_t now) {
    PayloadSos s{event_id_, zone_};
    if (!io_.send(MSG_SOS, &s, sizeof(s), true, event_id_)) LOGE(MOD, "SOS not queued");
    enter(TAG_ALERT_SENT, now);
    io_.buzz(ct::BUZ_ALARM_START);
}

void TagFsm::on_button(ButtonLogic::Event ev, uint32_t now) {
    if (ev == ButtonLogic::NONE || ev == ButtonLogic::PRESSED) return;

    switch (state_) {
        case TAG_IDLE:
            if (ev == ButtonLogic::LONG) {
                event_id_ = io_.new_event_id();
                zone_ = io_.zone_now();
                scream_also_ = false;
                LOGI(MOD, "SOS (long press), event %u", event_id_);
                send_sos(now);
            }
            break;

        case TAG_CANCEL_WINDOW:
            if (ev == ButtonLogic::SHORT) {
                const uint32_t d = now - t_detect_;
                PayloadCancel c{event_id_, (uint16_t)(d > 65535 ? 65535 : d)};
                if (!io_.send(MSG_CANCEL, &c, sizeof(c), true, event_id_)) LOGE(MOD, "CANCEL not queued");
                LOGI(MOD, "cancelled by worker after %lu ms", (unsigned long)d);
                enter(TAG_IDLE, now);
                io_.flash_led(ct::LED_CANCEL_CONFIRM);
                io_.buzz(ct::BUZ_CANCEL_CONFIRM);
            } else if (ev == ButtonLogic::LONG) {
                LOGI(MOD, "long press in cancel window: SOS for event %u", event_id_);
                send_sos(now);
                io_.send_imu_window(event_id_);
            }
            break;

        case TAG_ALERT_SENT:
        case TAG_ALERT_ACKED:
            LOGD(MOD, "button ignored in %s", state_name(state_));
            break;

        case TAG_STREAM:
            break;
    }
}

void TagFsm::on_central_acked(uint8_t acked_type, uint16_t event_id, uint32_t now) {
    if (state_ != TAG_ALERT_SENT || event_id != event_id_) return;
    if (acked_type != MSG_FALL && acked_type != MSG_SOS && acked_type != MSG_SCREAM) return;
    LOGI(MOD, "%s acknowledged by central", type_name(acked_type));
    enter(TAG_ALERT_ACKED, now);
    io_.buzz(ct::BUZ_ACKED);
}

void TagFsm::on_notify(uint16_t event_id, uint8_t status, bool retained, uint32_t now) {
    const bool alert = state_ == TAG_ALERT_SENT || state_ == TAG_ALERT_ACKED;

    if (alert && event_id == event_id_) {
        switch (status) {
            case NOTIFY_ANNOUNCED:
                if (state_ == TAG_ALERT_SENT) {
                    enter(TAG_ALERT_ACKED, now);
                    io_.buzz(ct::BUZ_ACKED);
                }
                break;
            case NOTIFY_SUPERVISOR:
                if (supervisor_coming_) break;   // retransmitted NOTIFY: cue once
                supervisor_coming_ = true;
                if (state_ == TAG_ALERT_SENT) enter(TAG_ALERT_ACKED, now);
                else refresh_outputs();
                io_.buzz(ct::BUZ_SUPERVISOR);
                LOGI(MOD, "supervisor is coming");
                break;
            case NOTIFY_RESOLVED:
                io_.cancel_pending(event_id_);
                LOGI(MOD, "event %u resolved by supervisor", event_id_);
                enter(TAG_IDLE, now);
                io_.buzz(ct::BUZ_RESOLVED);
                break;
            default:
                break;
        }
        return;
    }

    // After a bracelet reset the central replays the open event (RETAINED):
    // adopt it so the worker keeps seeing that help is on the way.
    if (state_ == TAG_IDLE && retained &&
        (status == NOTIFY_ANNOUNCED || status == NOTIFY_SUPERVISOR)) {
        event_id_ = event_id;
        supervisor_coming_ = status == NOTIFY_SUPERVISOR;
        LOGI(MOD, "retained alarm %u restored after reset", event_id_);
        enter(TAG_ALERT_ACKED, now);
    }
}

void TagFsm::on_central_link(bool online, uint32_t now) {
    if (online == central_online_) return;
    central_online_ = online;
    if (state_ == TAG_IDLE) refresh_outputs();
    (void)now;
}

void TagFsm::tick(uint32_t now) {
    if (state_ == TAG_CANCEL_WINDOW && (uint32_t)(now - t_state_) >= ct::CANCEL_WINDOW_MS) {
        PayloadFall f{event_id_, p_fall_, peak_mg_, io_.worn(), zone_};
        if (!io_.send(MSG_FALL, &f, sizeof(f), true, event_id_)) LOGE(MOD, "FALL not queued");
        io_.send_imu_window(event_id_);
        LOGI(MOD, "no cancel within %lu s: FALL sent (worn=%u)",
             (unsigned long)(ct::CANCEL_WINDOW_MS / 1000), f.worn);
        if (scream_also_) send_scream();   // after the FALL: the central raises the event to R3
        enter(TAG_ALERT_SENT, now);
    }
}

}  // namespace tag
