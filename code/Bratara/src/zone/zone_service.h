// =============================================================================
//  zone_service.h  -  The bracelet's ZoneTracker, safe to use from two tasks
// -----------------------------------------------------------------------------
//    comm_task  : on_rssi() for every anchor / central frame, tick() at 2 Hz
//    sense_task : current() for SOS / heartbeat, before_impact() at a fall
//  Every call takes a short critical section (the tracker is a few hundred
//  bytes of plain data, no blocking inside).
// =============================================================================
#pragma once

#include <stdint.h>

namespace zone_service {

void    begin();
void    on_rssi(uint8_t node_id, int8_t rssi, uint32_t now);
void    tick(uint32_t now);            // decision + history + periodic calibration log
uint8_t current();
uint8_t before_impact(uint32_t t_detect);

}  // namespace zone_service
