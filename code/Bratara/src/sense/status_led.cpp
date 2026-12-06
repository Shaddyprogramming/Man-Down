// =============================================================================
//  status_led.cpp
// =============================================================================
#include "status_led.h"

#include <Arduino.h>

void StatusLed::begin(int pin, uint32_t now) {
    pin_ = pin;
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
    level_ = false;
    base_.play(constant_pattern(false), now);
}

void StatusLed::set_base(const BlinkPattern& p, uint32_t now) { base_.play(p, now); }

void StatusLed::flash(const BlinkPattern& p, uint32_t now) {
    overlay_.play(p, now, true);
    overlay_on_ = true;
}

void StatusLed::update(uint32_t now) {
    bool on;
    if (overlay_on_) {
        on = overlay_.update(now);
        if (overlay_.finished()) {
            overlay_on_ = false;
            on = base_.update(now);
        }
    } else {
        on = base_.update(now);
    }
    if (on != level_) {
        level_ = on;
        digitalWrite(pin_, on ? HIGH : LOW);
    }
}
