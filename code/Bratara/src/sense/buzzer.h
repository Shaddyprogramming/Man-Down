// =============================================================================
//  buzzer.h  -  Buzzer on GPIO20 (to GND): steady pattern + one-shot cues
// -----------------------------------------------------------------------------
//  set_base(): the pattern of the current state (cancel window, alert sent,
//              locator chirp while help is coming, silent otherwise)
//  cue():      a one-shot sound (fall detected, cancelled, help notified,
//              supervisor coming, resolved) played on top, then the base resumes
//  Drive: LEDC square wave at BUZZER_TONE_HZ (passive piezo or active buzzer),
//  or a plain HIGH level when BUZZER_TONE_HZ is 0 (active buzzer only).
// =============================================================================
#pragma once

#include <stdint.h>

#include "blink_pattern.h"

class Buzzer {
public:
    // Call first thing in setup(): drives the pin LOW (silent) before anything else.
    static void silence_early(int pin);

    void begin(int pin, uint32_t now);
    void set_base(const BlinkPattern& p, uint32_t now);
    void cue(const BlinkPattern& p, uint32_t now);
    void update(uint32_t now);
    bool on() const { return level_; }

private:
    void drive(bool on);

    int         pin_ = -1;
    bool        level_ = false;
    bool        tone_ = false;
    bool        cue_on_ = false;
    BlinkPlayer base_;
    BlinkPlayer cue_;
};
