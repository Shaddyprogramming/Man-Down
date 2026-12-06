// =============================================================================
//  adc_stream.h  -  Continuous ADC (DMA): KY-038 microphone + pulse sensor
// -----------------------------------------------------------------------------
//  The ESP32-C3 cannot mix analogRead() and continuous mode on ADC1, so both
//  analog sensors come from one hardware-timed stream (pattern mic, mic, mic,
//  pulse at 64 kHz):
//    * mic   (GPIO1): 3 readings averaged -> 16 kHz, DC removed, x MIC_GAIN
//                     -> scream front end; every 0.5 s a window goes to scream_task
//    * pulse (GPIO0): 160 readings averaged -> 100 Hz, in mV -> PulseProcessor
//                     (worn / bpm). The averaging spans one full lamp-flicker period.
//  Runs above infer/comm: the DMA pool (16 ms) must be emptied in time.
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "scream_front.h"

namespace adc_stream {

// Starts the ADC. windows: queue (1 slot, overwritten) of scream::Window for
// scream_task, nullptr when scream detection is off.
bool init(QueueHandle_t windows);
void task(void* arg);

const scream::Front& front();   // read by scream_task (mel ring)

}  // namespace adc_stream
