// =============================================================================
//  scream_task.h  -  Lowest priority: scream network on each complete window
// -----------------------------------------------------------------------------
//  adc_stream hands over a window every 0.5 s (1 slot, overwritten: if this
//  task is still busy the older window is skipped and the run of hits restarts,
//  as in the notebook's code). Quiet windows cost nothing (loudness gate).
//  2 windows in a row >= 0.82 -> FsmEvent SCREAM_DETECTED, then 10 s refractory.
//  Windows during which the bracelet's own buzzer sounded are skipped.
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace scream_task {

QueueHandle_t init();   // network check + the window queue (nullptr: disabled / failed)
void task(void* arg);

}  // namespace scream_task
