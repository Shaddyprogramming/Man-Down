// =============================================================================
//  activity.h  -  activity_mg = std-dev of |a| over the last second
// -----------------------------------------------------------------------------
//  Sent in every heartbeat; the central uses it for the 15 s immobility check
//  and the pulse code uses it to decide whether bpm can be trusted.
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"

class ActivityMeter {
public:
    // raw: sensor LSB (ax ay az ...). Returns |a| of this sample in mg.
    uint16_t add(const int16_t raw[6]);

    uint16_t activity_mg() const { return activity_mg_; }

    // |a| in mg for a raw accel triplet (shared with the peak computation).
    static uint16_t magnitude_mg(const int16_t raw[6]);

private:
    static constexpr uint16_t N = cfg::tag::ACTIVITY_SAMPLES;
    float    mag_mg_[N] = {};
    uint16_t idx_   = 0;
    uint16_t count_ = 0;
    uint16_t activity_mg_ = 0;
};
