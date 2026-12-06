// =============================================================================
//  imu_sample.h  -  One IMU sample as stored in the ring buffer
// =============================================================================
#pragma once

#include <stdint.h>

#include "protocol.h"

struct ImuSample {
    int16_t  raw[proto::IMU_AXES];   // sensor LSB, sensor frame: ax ay az gx gy gz
    uint32_t t_ms;                   // millis() at data-ready
};
