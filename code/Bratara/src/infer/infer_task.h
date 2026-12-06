// =============================================================================
//  infer_task.h  -  Medium-priority inference task
// -----------------------------------------------------------------------------
//  Woken by imu_task every 12 samples (0.48 s). Copies the last 50 samples
//  (2 s), converts them (prep::raw_to_physical), runs the model, measures the
//  inference time and applies the decision rule. On detection it stores the
//  window and posts FALL_DETECTED to the state machine.
//  Idle in STREAM mode (no inference while collecting data).
// =============================================================================
#pragma once

namespace infer {

bool init();          // model::init(), logs backend + arena
void task(void* arg);

}  // namespace infer
