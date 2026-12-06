// =============================================================================
//  liveness.h  -  Last Will tracking for one remote node (platform-neutral)
// -----------------------------------------------------------------------------
//  seen(now) on every valid frame from the node (any type, ACKs included).
//  update(now) returns true when the online/offline state changed:
//    offline -> online : first frame after silence
//    online  -> offline: no frame for cfg::link::NODE_LOST_MS (5 s)
//                        (or the timeout given to the constructor)
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"

class Liveness {
public:
    explicit Liveness(uint32_t lost_ms = cfg::link::NODE_LOST_MS) : lost_ms_(lost_ms) {}

    void seen(uint32_t now) {
        last_ = now;
        ever_ = true;
    }

    // Returns true on a state change. 'online()' gives the new state.
    bool update(uint32_t now) {
        const bool on = ever_ && (uint32_t)(now - last_) < lost_ms_;
        if (on == online_) return false;
        online_ = on;
        if (!on) lost_count_++;
        return true;
    }

    bool     online() const { return online_; }
    bool     ever_seen() const { return ever_; }
    uint32_t last_seen() const { return last_; }
    uint32_t silent_ms(uint32_t now) const { return ever_ ? now - last_ : 0; }
    uint32_t lost_count() const { return lost_count_; }

private:
    uint32_t lost_ms_;
    uint32_t last_ = 0;
    uint32_t lost_count_ = 0;
    bool     ever_ = false;
    bool     online_ = false;
};
