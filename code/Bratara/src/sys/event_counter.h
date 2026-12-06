// =============================================================================
//  event_counter.h  -  Persistent event_id counter (NVS)
// -----------------------------------------------------------------------------
//  event_id must not repeat after a reboot, otherwise the central could take a
//  new fall for an event it already closed. Stored in NVS, never 0
//  (0 is reserved for STREAM frames).
// =============================================================================
#pragma once

#include <stdint.h>

namespace event_counter {

void     begin();
uint16_t next();
uint16_t last();

}  // namespace event_counter
