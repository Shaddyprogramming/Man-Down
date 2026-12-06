// =============================================================================
//  alert_outputs.h  -  Buzzer + one LED, noise proportional to risk
// -----------------------------------------------------------------------------
//  Mode         Buzzer (active LOW)               LED (D6)
//  CONNECTING   off                               1 blink / 5 s   (no central yet)
//  NOBODY       off                               1 blink / 5 s   (no bracelet heard yet)
//  TAG_LOST     2 short beeps, then every 30 s    1 blink / 5 s   (a bracelet went silent)
//  NORMAL       off                               2 blinks / 5 s  (bracelet connected)
//  INFO         off                               2 blinks / 5 s  (R1, e.g. a scream alone: screen only)
//  R2           200 ms every 2 s                  every 0.5 s
//  R3           500 ms on / 500 ms off            every 0.5 s
//  ESCALATION   100 ms on / 100 ms off            every 0.5 s
//  ACKED        off                               steady on
//  LOST         2 short beeps, then every 30 s    every 0.5 s     (central lost)
// =============================================================================
#pragma once

#include <stdint.h>

#include "blink_pattern.h"

enum class AlertMode : uint8_t { CONNECTING, NOBODY, TAG_LOST, NORMAL, INFO, R2, R3, ESCALATION, ACKED, LOST };

const char* alert_mode_name(AlertMode m);

class AlertOutputs {
public:
    // Buzzer pin must already be HIGH (silent): see main.cpp, first line.
    void begin(uint32_t now);
    void set_mode(AlertMode m, uint32_t now);
    void update(uint32_t now);
    AlertMode mode() const { return mode_; }

private:
    AlertMode   mode_ = AlertMode::CONNECTING;
    bool        initialised_ = false;
    BlinkPlayer buzzer_, led_;
    bool        buz_level_ = false, led_level_ = false;
};
