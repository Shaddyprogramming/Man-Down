// =============================================================================
//  decision.h  -  Fall decision rule (pure logic, no RTOS)
// -----------------------------------------------------------------------------
//    fall detected  =  p_fall >= P_FALL_THRESHOLD in CONSECUTIVE_HITS
//                      consecutive inferences (2 x 0.48 s ~ 1 s)
//    after an event =  further detections ignored for REFRACTORY_MS (30 s)
//    not armed      =  state machine not in IDLE: counter is held at zero
//  All thresholds come from config.h and are tuned after acceptance tests.
// =============================================================================
#pragma once

#include <stdint.h>

class FallDecision {
public:
    // Feed one inference. Returns true exactly once per detected fall.
    bool update(float p_fall, uint32_t now, bool armed);

    bool    in_refractory(uint32_t now) const;
    uint8_t hits() const { return hits_; }
    void    reset() { hits_ = 0; }

private:
    uint8_t  hits_ = 0;
    bool     refractory_ = false;
    uint32_t refractory_t0_ = 0;
};
