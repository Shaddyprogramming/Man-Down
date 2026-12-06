// =============================================================================
//  buzzer.cpp
// =============================================================================
#include "buzzer.h"

#include <Arduino.h>

#include "config.h"
#include "log.h"

namespace ct = cfg::tag;
static const char* MOD = "BUZZER";

void Buzzer::silence_early(int pin) {
    // Core 3.x refuses digitalWrite() on a pin that is not a GPIO yet:
    // pinMode first (output latch resets to LOW), then make it explicit.
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

void Buzzer::begin(int pin, uint32_t now) {
    pin_ = pin;
    level_ = false;
    tone_ = false;
    if (ct::BUZZER_TONE_HZ > 0) {
        tone_ = ledcAttach(pin_, ct::BUZZER_TONE_HZ, ct::BUZZER_DUTY_BITS);
        if (!tone_) LOGW(MOD, "LEDC attach failed on GPIO%d: falling back to a plain HIGH level", pin_);
        else ledcWrite(pin_, 0);
    }
    if (!tone_) silence_early(pin_);
    base_.play(ct::BUZ_OFF, now);
    LOGI(MOD, "GPIO%d, %s", pin_, tone_ ? "tone" : "DC level");
}

void Buzzer::drive(bool on) {
    if (on == level_) return;
    level_ = on;
    if (tone_) ledcWrite(pin_, on ? (1u << (ct::BUZZER_DUTY_BITS - 1)) : 0);   // 50 % duty
    else digitalWrite(pin_, on ? HIGH : LOW);
}

void Buzzer::set_base(const BlinkPattern& p, uint32_t now) { base_.play(p, now); }

void Buzzer::cue(const BlinkPattern& p, uint32_t now) {
    cue_.play(p, now, true);
    cue_on_ = true;
}

void Buzzer::update(uint32_t now) {
    if (pin_ < 0) return;
    bool on;
    if (cue_on_) {
        on = cue_.update(now);
        if (cue_.finished()) {
            cue_on_ = false;
            on = base_.update(now);
        }
    } else {
        on = base_.update(now);
    }
    drive(ct::BUZZER_ENABLED && on);
}
