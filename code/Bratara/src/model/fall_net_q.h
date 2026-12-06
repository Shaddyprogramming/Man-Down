// =============================================================================
//  fall_net_q.h  -  Fixed-point port of the trained fall network
// -----------------------------------------------------------------------------
//  Same network, same math as networks/FallDetectorESP32/fall_detector.h
//  (FallDetector::predict), with the convolutions in integers:
//    * weights: 12-bit per output channel (scale = max|w| / 2047), computed
//      by the compiler from the float weights in fall_model.h, kept in flash
//    * activations: 12-bit per layer (block floating point: scale = max|x| / 2047)
//    * accumulators: int32 (bounded: in_channels * kernel * 2047 * 2047 < 2^31,
//      checked at init)
//    * normalisation, bias, ReLU, pooling and the last layer stay in float
//
//  Why: the ESP32-C3 has no FPU. The float network costs ~162 M instructions
//  per window (>= 1 s at 160 MHz, measured in QEMU) but the model must run
//  every 0.2 s. Integer multiply is single-cycle on the C3.
//
//  Accuracy vs the float network (notebook test data, run on the PC):
//    |dp| <= 0.0023 on the 8 test windows, <= 0.0018 over the test recording,
//    alarm on the same sample (129). Re-checked on the board by bratara_equiv.
//
//  The float network files are never edited: re-exporting them from the
//  notebook is enough, the next build recomputes the integer weights.
// =============================================================================
#pragma once

#include <stdint.h>

namespace fallnet {

// Load-time preparation. False if the exported network does not fit the
// integer bounds or the buffers (then the backend reports a model fault).
bool init();

// Fall probability (0..1) of one window: FALL_WINDOW rows of
// (ax, ay, az [g], gx, gy, gz [dps]), oldest first, network axes.
float predict(const float* window);

// RAM used by the integer engine (weights + buffers), for the boot log.
uint32_t ram_bytes();

}  // namespace fallnet
