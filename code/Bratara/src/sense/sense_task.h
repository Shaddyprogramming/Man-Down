// =============================================================================
//  sense_task.h  -  Low-priority task: button, LED, buzzer, state machine
// -----------------------------------------------------------------------------
//  Runs every 10 ms (the pulse sensor is read by audio/adc_stream):
//    * button (GPIO4) debounce 30 ms, short / long (3 s) press
//    * state machine: button events + events from infer / comm queues
//    * LED (GPIO10) and buzzer (GPIO20) patterns
// =============================================================================
#pragma once

namespace sense {

// Returns true if the button is held at power-on for STREAM_BOOT_HOLD_MS
// (data-collection mode). Call first thing in setup().
bool boot_hold_selects_stream();

bool init(bool stream_mode);
void task(void* arg);

}  // namespace sense
