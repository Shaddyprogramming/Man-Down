// =============================================================================
//  detection_store.h  -  The 2 s IMU window that triggered the last detection
// -----------------------------------------------------------------------------
//  Written by infer_task at detection time, read by comm_task when the cancel
//  window expires and the window is sent as 3 IMU_FRAG (19 + 19 + 12 samples).
//  Protected by a mutex (two different tasks).
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"
#include "imu/imu_sample.h"

namespace detection {

struct Snapshot {
    uint16_t event_id;   // filled when the state machine assigns the event
    uint16_t n;
    int16_t  raw[cfg::tag::WINDOW_SAMPLES][6];
};

void init();
void store(const ImuSample* window, uint16_t n);
void set_event_id(uint16_t event_id);
bool copy(Snapshot& out);   // false if nothing stored

}  // namespace detection
