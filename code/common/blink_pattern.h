// =============================================================================
//  blink_pattern.h  -  On/off sequencer for LEDs and buzzers (platform-neutral)
// -----------------------------------------------------------------------------
//  A pattern is a list of {on_ms, off_ms} steps, played once or repeated.
//  count == 0 means "constant level" (always on / always off).
//  BlinkPlayer::update(now) returns the desired output: true = active.
//  The caller maps "active" to the pin polarity (e.g. buzzer active LOW).
//  Patterns are defined in config.h so every timing stays tunable.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

struct BlinkStep {
    uint16_t on_ms;
    uint16_t off_ms;
};

struct BlinkPattern {
    const BlinkStep* steps;
    uint8_t          count;    // 0 => constant 'level'
    bool             repeat;
    bool             level;    // used only when count == 0
};

template <size_t N>
constexpr BlinkPattern make_pattern(const BlinkStep (&s)[N], bool repeat) {
    return BlinkPattern{s, static_cast<uint8_t>(N), repeat, false};
}

constexpr BlinkPattern constant_pattern(bool on) {
    return BlinkPattern{nullptr, 0, false, on};
}

inline bool same_pattern(const BlinkPattern& a, const BlinkPattern& b) {
    return a.steps == b.steps && a.count == b.count && a.repeat == b.repeat && a.level == b.level;
}

class BlinkPlayer {
public:
    // Start a pattern. If the same pattern is already playing it continues
    // (no visible restart) unless restart == true.
    void play(const BlinkPattern& p, uint32_t now, bool restart = false) {
        if (!restart && active_ && same_pattern(p, pat_)) return;
        pat_    = p;
        idx_    = 0;
        in_on_  = true;
        t0_     = now;
        done_   = false;
        active_ = true;
    }

    // Desired output at 'now'.
    bool update(uint32_t now) {
        if (!active_) return false;
        if (pat_.count == 0) return pat_.level;
        if (done_) return false;
        // Catch up on missed transitions (bounded, zero-length steps are legal).
        for (uint8_t guard = 0; guard < 2 * 32; ++guard) {
            const BlinkStep& st = pat_.steps[idx_];
            const uint32_t dur = in_on_ ? st.on_ms : st.off_ms;
            if ((uint32_t)(now - t0_) < dur) break;
            t0_ += dur;
            if (in_on_) {
                in_on_ = false;
            } else {
                in_on_ = true;
                if (++idx_ >= pat_.count) {
                    if (!pat_.repeat) { done_ = true; return false; }
                    idx_ = 0;
                }
            }
        }
        return in_on_ && pat_.steps[idx_].on_ms > 0;
    }

    bool finished() const { return active_ && pat_.count > 0 && done_; }
    bool is_playing(const BlinkPattern& p) const { return active_ && same_pattern(p, pat_); }
    void stop() { active_ = false; }

private:
    BlinkPattern pat_{nullptr, 0, false, false};
    uint8_t  idx_    = 0;
    bool     in_on_  = false;
    bool     done_   = false;
    bool     active_ = false;
    uint32_t t0_     = 0;
};
