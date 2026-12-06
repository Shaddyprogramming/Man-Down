// =============================================================================
//  status_led.h  -  Alert LED on GPIO10 (active HIGH): base pattern + overlay
// -----------------------------------------------------------------------------
//  set_base(): the steady pattern of the current state.
//  flash():    a one-shot pattern (e.g. 2 confirm pulses after CANCEL) that
//              plays once on top, then the base pattern resumes.
// =============================================================================
#pragma once

#include <stdint.h>

#include "blink_pattern.h"

class StatusLed {
public:
    void begin(int pin, uint32_t now);
    void set_base(const BlinkPattern& p, uint32_t now);
    void flash(const BlinkPattern& p, uint32_t now);
    void update(uint32_t now);

private:
    int         pin_ = -1;
    bool        level_ = false;
    bool        overlay_on_ = false;
    BlinkPlayer base_;
    BlinkPlayer overlay_;
};
