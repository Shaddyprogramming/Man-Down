// =============================================================================
//  decision.cpp
// =============================================================================
#include "decision.h"

#include "config.h"

namespace ct = cfg::tag;

bool FallDecision::in_refractory(uint32_t now) const {
    return refractory_ && (uint32_t)(now - refractory_t0_) < ct::REFRACTORY_MS;
}

bool FallDecision::update(float p_fall, uint32_t now, bool armed) {
    if (!armed || in_refractory(now)) {
        hits_ = 0;
        return false;
    }
    refractory_ = false;

    if (p_fall >= ct::P_FALL_THRESHOLD) {
        if (hits_ < 255) hits_++;
    } else {
        hits_ = 0;
    }

    if (hits_ >= ct::CONSECUTIVE_HITS) {
        hits_ = 0;
        refractory_ = true;
        refractory_t0_ = now;
        return true;
    }
    return false;
}
