// =============================================================================
//  model.h  -  Fall-detection model interface (backend chosen at build time)
// -----------------------------------------------------------------------------
//    MODEL_BACKEND_NATIVE the trained network from the notebook
//                         (networks/FallDetectorESP32), run by the fixed-point
//                         port in fall_net_q.cpp. DEFAULT.
//    MODEL_BACKEND_STUB   heuristic stand-in (impact + stillness), no ML.
//    MODEL_BACKEND_TFLM   .tflite int8 through TensorFlow Lite Micro.
//    MODEL_BACKEND_EI     Edge Impulse exported Arduino library.
//
//  Input: one window of WINDOW_LEN samples, oldest first, already converted
//  to physical units (g, dps) and remapped to the dataset axes
//  (prep::raw_to_physical). Normalisation / quantisation happen inside run(),
//  exactly like in the training script.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "model_contract.h"

#define MODEL_BACKEND_STUB 1
#define MODEL_BACKEND_TFLM 2
#define MODEL_BACKEND_EI   3
#define MODEL_BACKEND_NATIVE 4

#ifndef MODEL_BACKEND
#define MODEL_BACKEND MODEL_BACKEND_NATIVE
#endif

namespace model {

using Window = float[contract::WINDOW_LEN][contract::CHANNELS];

struct Output {
    bool     ok        = false;
    float    p_fall    = 0.0f;   // 0..1
    bool     quantized = false;  // true when q_fall is meaningful (int8 model)
    int8_t   q_fall    = 0;      // raw int8 output of the fall class
    uint32_t infer_us  = 0;      // interpreter time only
};

bool        init();
const char* backend_name();
size_t      arena_used_bytes();   // 0 when not applicable

Output run(const Window& w);

// Preprocessing only (normalise + quantise with the input tensor's own
// scale / zero_point), exactly as run() does. Used by the equivalence test to
// check preprocessing byte for byte. False if the backend has no int8 input.
bool quantize_input(const Window& w, int8_t* out, size_t n);

}  // namespace model
