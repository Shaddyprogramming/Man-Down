// =============================================================================
//  receiver_app.cpp
// =============================================================================
#include "receiver_app.h"

#include <string.h>

#include "comm/central_link.h"
#include "config.h"
#include "log.h"
#include "model/alarm_store.h"
#include "ui/alert_outputs.h"
#include "ui/screens.h"

namespace app {

using namespace proto;
namespace cr = cfg::rx;
static const char* MOD = "APP";

static store::AlarmStore s_store;
static AlertOutputs      s_out;
static TextView*         s_lcd = nullptr;
static uint32_t          s_show_last_until = 0;
static bool              s_show_last = false;

void begin(TextView* view, uint32_t now) {
    s_lcd = view;
    s_store.begin();
    s_out.begin(now);
}

void on_message(const MsgHeader& h, const uint8_t* payload, size_t len, uint32_t now) {
    const bool retained = (h.flags & FLAG_RETAINED) != 0;
    switch (h.type) {
        case MSG_ALARM: {
            PayloadAlarm a;
            memset(&a, 0, sizeof(a));
            memcpy(&a, payload, len < sizeof(a) ? len : sizeof(a));
            s_store.on_alarm(a, now);
            LOGI(MOD, "ALARM TAG%u event %u R%u reason 0x%02X age %us%s", a.tag_id, a.event_id, a.level,
                 a.reason, a.age_s, retained ? " (retained)" : "");
            if (a.reason & REASON_FLAG_ESCALATED) LOGW(MOD, "event %u ESCALATED", a.event_id);
            break;
        }
        case MSG_STATE: {
            PayloadState s;
            memset(&s, 0, sizeof(s));
            memcpy(&s, payload, len < sizeof(s) ? len : sizeof(s));
            s_store.on_state(s, now);
            LOGI(MOD, "STATE TAG%u online=%u R%u event=%u seen %us ago%s", s.tag_id, s.online, s.level,
                 s.active_event, s.last_seen_s, retained ? " (retained)" : "");
            break;
        }
        case MSG_HB_CENTRAL:
            break;   // liveness handled by central_link
        default:
            LOGD(MOD, "unexpected %s", type_name(h.type));
            break;
    }
}

void on_link(bool central_online, uint32_t now) {
    (void)central_online;
    (void)now;
}

static void send_ack(store::Alarm& a, uint8_t action, uint32_t now) {
    PayloadAlarmAck ack{a.event_id, action};
    const bool ok = central_link::send(MSG_ALARM_ACK, &ack, sizeof(ack), true, a.event_id, now);
    LOGI(MOD, "ALARM_ACK event %u action %u (%s)%s", a.event_id, action,
         action == ACTION_COMING ? "vin" : "rezolvat", ok ? "" : " NOT QUEUED");
    if (!central_link::central_online()) LOGW(MOD, "central offline: the ACK may not arrive");
}

void on_button(ButtonLogic::Event ev, uint32_t now) {
    store::Alarm* top = s_store.top();
    switch (ev) {
        case ButtonLogic::SHORT:
            if (top) {
                top->acked_local = true;   // buzzer stops at once
                send_ack(*top, ACTION_COMING, now);
            } else {
                s_show_last = true;
                s_show_last_until = now + cr::LAST_EVENT_SHOW_MS;
            }
            break;
        case ButtonLogic::LONG:
            if (top) {
                top->resolve_sent = true;
                send_ack(*top, ACTION_RESOLVED, now);
            }
            break;
        default:
            break;
    }
}

static AlertMode choose_mode(const store::Alarm* top) {
    if (top && top->level <= R1_INFO) return AlertMode::INFO;   // shown on the screen, no noise
    if (top) {
        if (top->acked()) return AlertMode::ACKED;
        if (top->escalated()) return AlertMode::ESCALATION;
        return top->level >= R3_CRITICAL ? AlertMode::R3 : AlertMode::R2;
    }
    if (!central_link::central_ever_seen()) return AlertMode::CONNECTING;
    if (!central_link::central_online()) return AlertMode::LOST;
    const store::TagView* t = s_store.first_tag();
    if (t && t->known && !t->online && !t->never_seen) return AlertMode::TAG_LOST;   // was there, went silent
    return s_store.tags_online() > 0 ? AlertMode::NORMAL : AlertMode::NOBODY;
}

void update(uint32_t now) {
    if (s_show_last && (int32_t)(now - s_show_last_until) >= 0) s_show_last = false;

    const store::Alarm* top = s_store.top();
    screens::Inputs in;
    in.now = now;
    in.central_ever_seen = central_link::central_ever_seen();
    in.central_online = central_link::central_online();
    in.top = top;
    in.tag = s_store.first_tag();
    in.tags_online = s_store.tags_online();
    in.show_last = s_show_last && !top;
    in.last = &s_store.last_event();

    screens::Lines lines;
    screens::compose(in, lines);
    if (s_lcd) s_lcd->set(lines);

    s_out.set_mode(choose_mode(top), now);
    s_out.update(now);
}

}  // namespace app
