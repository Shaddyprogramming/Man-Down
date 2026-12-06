// =============================================================================
//  scream_net_q.h  -  Fixed-point port of the trained scream network
// -----------------------------------------------------------------------------
//  Same network as networks/ScreamDetectorESP32/scream_detector.h (predict),
//  fed by the streaming front end (audio/scream_front). Convolutions in
//  integers, like fall_net_q:
//    * activations: 12-bit, one scale per CHANNEL (stored as int16, already
//      zero-padded for the next 3x3 layer: no bounds checks in the hot loop)
//    * weights: 12-bit per output channel, built on the fly from the float
//      weights in flash with the input channel scales folded in (no 39 KB
//      RAM copy)
//    * int32 sums: bounded by 32 * 9 * 2047^2 ~ 1.2e9, checked at init
//    * bias, ReLU, max pool, the last layer and the log stay in float
//  RAM ~22 KB. Accuracy vs the notebook's float code: tools/host_tests (make scream).
// =============================================================================
#pragma once

#include <stdint.h>

#include "audio/scream_front.h"

namespace screamnet {

// False if the exported network does not fit the buffers / integer bounds.
bool init();

// Scream probability (0..1) of a complete window. *level = its RMS (full
// scale 1.0); quieter than the notebook's SCREAM_MIN_RMS -> 0 without running
// the network. -1 if the window's frames were overwritten before the copy
// (the caller was too late).
float predict(const scream::Front& front, const scream::Window& w, float* level);

uint32_t ram_bytes();

}  // namespace screamnet
