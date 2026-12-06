// =============================================================================
//  model_ei.cpp  -  Edge Impulse backend (exported Arduino library)
// -----------------------------------------------------------------------------
//  Use when the model is delivered as an Edge Impulse library instead of a
//  .tflite file. Add the exported library to lib/ and set
//      -DMODEL_BACKEND=3 -DEI_INFERENCING_HEADER=\"<project>_inferencing.h\"
//  Edge Impulse runs its own DSP block: feed it the window in the same units
//  and axis order used when the data was uploaded (here g and dps).
//  run_classifier() owns the preprocessing; the equivalence test compares
//  against the EI Python SDK instead of tf.lite.Interpreter.
// =============================================================================
#include "model.h"

#if MODEL_BACKEND == MODEL_BACKEND_EI

#if !MODEL_CONTRACT_CONFIRMED && !defined(MODEL_ALLOW_UNCONFIRMED_CONTRACT)
#error "model_contract.h is not confirmed by the training team (see the brief)."
#endif

#ifndef EI_INFERENCING_HEADER
#error "define EI_INFERENCING_HEADER, e.g. -DEI_INFERENCING_HEADER=\\\"mandown_inferencing.h\\\""
#endif

#include <Arduino.h>
#include <string.h>

#include EI_INFERENCING_HEADER
#include "log.h"

namespace model {

static const char* MOD = "MODEL";
static float s_features[contract::WINDOW_LEN * contract::CHANNELS];

static int get_data(size_t offset, size_t length, float* out) {
    memcpy(out, s_features + offset, length * sizeof(float));
    return 0;
}

bool init() {
    if (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE != contract::WINDOW_LEN * contract::CHANNELS) {
        LOGE(MOD, "EI frame size %d != %d", (int)EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE,
             contract::WINDOW_LEN * contract::CHANNELS);
        return false;
    }
    return true;
}

const char* backend_name() { return "edge-impulse"; }
size_t arena_used_bytes() { return 0; }
bool quantize_input(const Window&, int8_t*, size_t) { return false; }

Output run(const Window& w) {
    Output o;
    for (uint16_t t = 0; t < contract::WINDOW_LEN; ++t)
        for (uint8_t c = 0; c < contract::CHANNELS; ++c)
            s_features[t * contract::CHANNELS + c] = w[t][c];

    signal_t signal;
    signal.total_length = contract::WINDOW_LEN * contract::CHANNELS;
    signal.get_data = &get_data;
    ei_impulse_result_t result;
    const uint32_t t0 = micros();
    const EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
    o.infer_us = micros() - t0;
    if (err != EI_IMPULSE_OK) {
        LOGE(MOD, "run_classifier error %d", (int)err);
        return o;
    }
    o.p_fall = result.classification[contract::FALL_CLASS_INDEX].value;
    o.ok = true;
    return o;
}

}  // namespace model

#endif  // MODEL_BACKEND_EI
