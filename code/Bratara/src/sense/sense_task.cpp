// =============================================================================
//  sense_task.cpp
// =============================================================================
#include "sense_task.h"

#include <Arduino.h>

#include "app/tag_app.h"
#include "button_logic.h"
#include "buzzer.h"
#include "config.h"
#include "fsm/tag_fsm.h"
#include "infer/detection_store.h"
#include "log.h"
#include "status_led.h"
#include "sys/event_counter.h"
#include "zone/zone_service.h"

namespace sense {

namespace ct = cfg::tag;
static const char* MOD = "SENSE";

static StatusLed      s_led;
static Buzzer         s_buzzer;
static ButtonLogic    s_button;
static tag::TagFsm    s_fsm;
static BlinkPattern   s_fsm_led = ct::LED_IDLE;   // pattern requested by the FSM

static bool button_raw() { return digitalRead(ct::PIN_BUTTON) == LOW; }

// ---------------------------------------------------------------- FSM I/O
static void io_set_led(const BlinkPattern& p) { s_fsm_led = p; }
static void io_flash_led(const BlinkPattern& p) { s_led.flash(p, millis()); }
static void io_set_buzzer(const BlinkPattern& p) { s_buzzer.set_base(p, millis()); }
static void io_buzz(const BlinkPattern& p) { s_buzzer.cue(p, millis()); }

static bool io_send(uint8_t type, const void* payload, uint8_t len, bool qos1, uint16_t key) {
    const bool ok = tag::post_tx(type, payload, len, qos1, key);
    if (!ok) LOGE(MOD, "TX queue full, %s lost", proto::type_name(type));
    return ok;
}

static void io_send_imu_window(uint16_t event_id) {
    detection::set_event_id(event_id);
    if (!tag::post_tx(tag::TX_IMU_WINDOW, nullptr, 0, false, event_id)) LOGE(MOD, "TX queue full (IMU)");
}

static void io_cancel_pending(uint16_t event_id) {
    tag::post_tx(tag::TX_CANCEL_EVENT, nullptr, 0, false, event_id);
}

static uint16_t io_new_event_id() { return event_counter::next(); }
static uint8_t  io_worn() { return tag::g_shared.worn.load(); }
static uint8_t  io_zone_now() { return zone_service::current(); }
static uint8_t  io_zone_before_impact(uint32_t t) { return zone_service::before_impact(t); }

static const tag::FsmIo kIo = {
    io_set_led, io_flash_led, io_set_buzzer, io_buzz,
    io_send, io_send_imu_window, io_cancel_pending, io_new_event_id, io_worn,
    io_zone_now, io_zone_before_impact,
};

// ---------------------------------------------------------------- dispatch
static void dispatch(const tag::FsmEvent& e, uint32_t now) {
    switch (e.type) {
        case tag::FsmEventType::FALL_DETECTED:
            s_fsm.on_fall_detected(e.p_fall, e.peak_mg, now);
            break;
        case tag::FsmEventType::CENTRAL_ACKED:
            s_fsm.on_central_acked(e.value, e.event_id, now);
            break;
        case tag::FsmEventType::NOTIFY:
            s_fsm.on_notify(e.event_id, e.value, (e.hdr_flags & proto::FLAG_RETAINED) != 0, now);
            break;
        case tag::FsmEventType::CENTRAL_LINK:
            s_fsm.on_central_link(e.value != 0, now);
            break;
        case tag::FsmEventType::SCREAM_DETECTED:
            s_fsm.on_scream_detected(e.p_fall, now);
            break;
    }
}

// ---------------------------------------------------------------- API
bool boot_hold_selects_stream() {
    pinMode(ct::PIN_BUTTON, INPUT_PULLUP);
    pinMode(ct::PIN_LED, OUTPUT);
    delay(ct::BUTTON_DEBOUNCE_MS);
    if (!button_raw()) return false;
    const uint32_t t0 = millis();
    while (millis() - t0 < ct::STREAM_BOOT_HOLD_MS) {
        if (!button_raw()) return false;   // released too early: normal mode
        digitalWrite(ct::PIN_LED, ((millis() - t0) / 100) % 2 ? HIGH : LOW);
        delay(ct::BUTTON_DEBOUNCE_MS);
    }
    digitalWrite(ct::PIN_LED, LOW);
    return true;
}

bool init(bool stream_mode) {
    const uint32_t now = millis();
    pinMode(ct::PIN_BUTTON, INPUT_PULLUP);
    s_led.begin(ct::PIN_LED, now);
    s_led.flash(ct::LED_BOOT, now);
    s_buzzer.begin(ct::PIN_BUZZER, now);
    s_buzzer.cue(ct::BUZ_BOOT, now);   // short chirp: buzzer wiring check
    // A button still held (STREAM selection) must not count as a press.
    s_button.begin(button_raw(), now, ct::BUTTON_DEBOUNCE_MS, ct::LONG_PRESS_MS);
    s_fsm.begin(kIo, stream_mode, now);
    tag::g_shared.fsm_state.store(s_fsm.state());
    return true;
}

void task(void*) {
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(ct::SENSE_TICK_MS));
        const uint32_t now = millis();
        // (the pulse sensor is read by audio/adc_stream, together with the microphone)

        // ---- button
        const ButtonLogic::Event ev = s_button.update(button_raw(), now);
        if (ev != ButtonLogic::NONE) s_fsm.on_button(ev, now);

        // ---- events from infer_task / comm_task
        tag::FsmEvent e;
        while (xQueueReceive(tag::fsm_queue(), &e, 0) == pdTRUE) dispatch(e, now);

        s_fsm.tick(now);
        tag::g_shared.fsm_state.store(s_fsm.state());

        // ---- LED: FSM pattern, or the fault pattern while idle with a dead IMU / model
        const bool fault = !tag::g_shared.imu_ok.load() ||
                           (!tag::g_shared.model_ok.load() && !tag::g_shared.stream_mode.load());
        const bool idle = s_fsm.state() == proto::TAG_IDLE;
        s_led.set_base((fault && idle) ? ct::LED_FAULT : s_fsm_led, now);
        s_led.update(now);
        s_buzzer.update(now);
        if (s_buzzer.on()) tag::g_shared.buzzer_on_ms.store(now);   // the scream detector skips these seconds
    }
}

}  // namespace sense
