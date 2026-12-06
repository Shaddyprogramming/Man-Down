// =============================================================================
//  alert_outputs.cpp
// =============================================================================
#include "alert_outputs.h"

#include <Arduino.h>

#include "config.h"
#include "log.h"

namespace cr = cfg::rx;

const char* alert_mode_name(AlertMode m) {
    switch (m) {
        case AlertMode::CONNECTING: return "CONNECTING";
        case AlertMode::NOBODY:     return "NOBODY";
        case AlertMode::TAG_LOST:   return "TAG_LOST";
        case AlertMode::NORMAL:     return "NORMAL";
        case AlertMode::INFO:       return "INFO";
        case AlertMode::R2:         return "R2";
        case AlertMode::R3:         return "R3";
        case AlertMode::ESCALATION: return "ESCALATION";
        case AlertMode::ACKED:      return "ACKED";
        case AlertMode::LOST:       return "LOST";
    }
    return "?";
}

void AlertOutputs::begin(uint32_t now) {
    pinMode(cr::PIN_LED, OUTPUT);
    digitalWrite(cr::PIN_LED, LOW);
    initialised_ = false;
    set_mode(AlertMode::CONNECTING, now);
}

void AlertOutputs::set_mode(AlertMode m, uint32_t now) {
    if (initialised_ && m == mode_) return;
    initialised_ = true;
    if (m != mode_) LOGI("ALERT", "%s -> %s", alert_mode_name(mode_), alert_mode_name(m));
    mode_ = m;
    switch (m) {
        case AlertMode::CONNECTING:
        case AlertMode::NOBODY:
            buzzer_.play(cr::BUZ_OFF, now); led_.play(cr::LED_NOBODY, now); break;
        case AlertMode::TAG_LOST:
            buzzer_.play(cr::BUZ_LOST, now, true); led_.play(cr::LED_NOBODY, now); break;
        case AlertMode::NORMAL:
        case AlertMode::INFO:
            buzzer_.play(cr::BUZ_OFF, now); led_.play(cr::LED_OK, now); break;
        case AlertMode::R2:
            buzzer_.play(cr::BUZ_R2, now); led_.play(cr::LED_PROBLEM, now); break;
        case AlertMode::R3:
            buzzer_.play(cr::BUZ_R3, now); led_.play(cr::LED_PROBLEM, now); break;
        case AlertMode::ESCALATION:
            buzzer_.play(cr::BUZ_ESCALATION, now); led_.play(cr::LED_PROBLEM, now); break;
        case AlertMode::ACKED:
            buzzer_.play(cr::BUZ_OFF, now); led_.play(cr::LED_ACKED, now); break;
        case AlertMode::LOST:
            buzzer_.play(cr::BUZ_LOST, now, true); led_.play(cr::LED_PROBLEM, now); break;
    }
}

void AlertOutputs::update(uint32_t now) {
    const bool b = buzzer_.update(now);
    const bool l = led_.update(now);
    if (b != buz_level_) {
        buz_level_ = b;
        digitalWrite(cr::PIN_BUZZER, (b == cr::BUZZER_ACTIVE_LOW) ? LOW : HIGH);
    }
    if (l != led_level_) {
        led_level_ = l;
        digitalWrite(cr::PIN_LED, l ? HIGH : LOW);
    }
}
