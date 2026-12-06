// =============================================================================
//  imu_task.h  -  High-priority sampling task (25 Hz, driven by the INT pin)
// -----------------------------------------------------------------------------
//  INT (GPIO3, data-ready) -> ISR gives a binary semaphore -> the task reads
//  one 14 B burst, pushes it into g_imu_ring, updates activity_mg and every
//  INFER_STRIDE samples notifies infer_task.
//  If INT stays silent for IMU_INT_TIMEOUT_MS the IMU is re-initialised.
// =============================================================================
#pragma once

#include <Wire.h>

namespace imu {

// Configure the sensor (called once from setup()). Failure is not fatal:
// the task keeps retrying and the LED shows the fault pattern.
bool init(TwoWire& wire);

void task(void* arg);

// Diagnostics
uint32_t samples_read();
uint32_t int_timeouts();
uint32_t read_errors();
// Samples stored since the IMU last (re)started and settled. The fall model
// only runs on a window made entirely of these.
uint32_t fresh_samples();

}  // namespace imu
