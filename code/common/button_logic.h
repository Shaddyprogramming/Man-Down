// =============================================================================
//  button_logic.h  -  Debounce + short / long press detection (platform-neutral)
// -----------------------------------------------------------------------------
//  Feed the raw pin level ("pressed" = true) and millis() every few ms.
//  Events:
//    PRESSED  debounced press edge
//    SHORT    released before long_ms
//    LONG     still held after long_ms (fires once, while held)
//  After LONG, the release produces no SHORT.
// =============================================================================
#pragma once

#include <stdint.h>

class ButtonLogic {
public:
    enum Event : uint8_t { NONE = 0, PRESSED, SHORT, LONG };

    void begin(bool raw_pressed, uint32_t now, uint32_t debounce_ms, uint32_t long_ms) {
        debounce_ms_ = debounce_ms;
        long_ms_     = long_ms;
        raw_         = raw_pressed;
        stable_      = raw_pressed;
        raw_since_   = now;
        press_t0_    = now;
        long_fired_  = false;
        // A button already held at boot must not generate events until released.
        ignore_      = raw_pressed;
    }

    // Swallow the current press (e.g. the boot-time hold that selected STREAM).
    void ignore_until_release() { ignore_ = stable_; }

    Event update(bool raw_pressed, uint32_t now) {
        if (raw_pressed != raw_) {
            raw_       = raw_pressed;
            raw_since_ = now;
        }
        if (raw_ != stable_ && (uint32_t)(now - raw_since_) >= debounce_ms_) {
            stable_ = raw_;
            if (stable_) {
                press_t0_   = now;
                long_fired_ = false;
                if (!ignore_) return PRESSED;
            } else {
                const bool was_ignored = ignore_;
                ignore_ = false;
                if (!was_ignored && !long_fired_) return SHORT;
            }
            return NONE;
        }
        if (stable_ && !ignore_ && !long_fired_ && (uint32_t)(now - press_t0_) >= long_ms_) {
            long_fired_ = true;
            return LONG;
        }
        return NONE;
    }

    bool     is_pressed() const { return stable_; }
    uint32_t held_ms(uint32_t now) const { return stable_ ? now - press_t0_ : 0; }

private:
    uint32_t debounce_ms_ = 30;
    uint32_t long_ms_     = 3000;
    bool     raw_         = false;
    bool     stable_      = false;
    bool     long_fired_  = false;
    bool     ignore_      = false;
    uint32_t raw_since_   = 0;
    uint32_t press_t0_    = 0;
};
