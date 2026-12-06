// =============================================================================
//  model_stub.cpp  -  Heuristic stand-in for the trained model
// -----------------------------------------------------------------------------
//  NOT the product detector. It only exists so the whole chain (cancel window,
//  QoS, central, receiver) can be demonstrated before the model is delivered.
//  Rule: a strong impact somewhere in the 2 s window, followed by a still tail
//  whose mean |a| is close to 1 g (lying down). Output is 0 or 1.
// =============================================================================
#include "model.h"

#if MODEL_BACKEND == MODEL_BACKEND_STUB

#include <Arduino.h>
#include <math.h>

#include "config.h"

namespace model {

namespace st = cfg::tag::stub;

bool init() { return true; }
const char* backend_name() { return "stub-heuristic"; }
size_t arena_used_bytes() { return 0; }
bool quantize_input(const Window&, int8_t*, size_t) { return false; }

Output run(const Window& w) {
    Output o;
    const uint32_t t0 = micros();

    float peak = 0.0f;
    for (uint16_t i = 0; i < contract::WINDOW_LEN; ++i) {
        const float m = sqrtf(w[i][0] * w[i][0] + w[i][1] * w[i][1] + w[i][2] * w[i][2]);
        if (m > peak) peak = m;
    }

    float mean = 0.0f, var = 0.0f;
    const uint16_t n = st::TAIL_SAMPLES;
    const uint16_t start = contract::WINDOW_LEN - n;
    for (uint16_t i = start; i < contract::WINDOW_LEN; ++i)
        mean += sqrtf(w[i][0] * w[i][0] + w[i][1] * w[i][1] + w[i][2] * w[i][2]);
    mean /= n;
    for (uint16_t i = start; i < contract::WINDOW_LEN; ++i) {
        const float d = sqrtf(w[i][0] * w[i][0] + w[i][1] * w[i][1] + w[i][2] * w[i][2]) - mean;
        var += d * d;
    }
    const float sd = sqrtf(var / n);

    const bool impact = peak >= st::IMPACT_G;
    const bool still  = sd <= st::STILL_STD_G && fabsf(mean - 1.0f) <= st::GRAVITY_TOL_G;
    o.p_fall   = (impact && still) ? 1.0f : 0.0f;
    o.ok       = true;
    o.infer_us = micros() - t0;
    return o;
}

}  // namespace model

#endif  // MODEL_BACKEND_STUB
