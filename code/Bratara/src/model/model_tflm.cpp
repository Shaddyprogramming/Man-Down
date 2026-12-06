// =============================================================================
//  model_tflm.cpp  -  TensorFlow Lite Micro backend (.tflite int8)
// -----------------------------------------------------------------------------
//  Library: Chirale_TensorFlowLite (TFLM for Arduino ESP32, pinned in
//  platformio.ini). Integration steps from the brief:
//    1. xxd -i model.tflite > model_data.h   (alignas(16) const array)
//    2. MicroMutableOpResolver with only the model's operators (model_ops.h)
//    3. arena starts at 40 KB, shrink to arena_used_bytes() + 20 %
//    4. preprocessing identical to training (preprocess.cpp)
//    5. dequantise the fall-class output into a probability
//    6. inference time and free RAM printed on Serial (infer_task)
//
//  Input layout assumed [1, 50, 6] row-major: index = t * 6 + c.
// =============================================================================
#include "model.h"

#if MODEL_BACKEND == MODEL_BACKEND_TFLM

#if !MODEL_CONTRACT_CONFIRMED && !defined(MODEL_ALLOW_UNCONFIRMED_CONTRACT)
#error "model_contract.h is not confirmed by the training team (see the brief: do not guess, ask before stage 3). Set MODEL_CONTRACT_CONFIRMED 1 once filled."
#endif

#include <Arduino.h>
#include <Chirale_TensorFlowLite.h>
#include <esp_timer.h>
#include <string.h>

#include "log.h"
#include "model_data.h"
#include "model_ops.h"
#include "preprocess.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/schema/schema_generated.h"

namespace model {

static const char* MOD = "MODEL";

alignas(16) static uint8_t s_arena[contract::ARENA_BYTES];

static tflite::MicroMutableOpResolver<MODEL_OP_COUNT> s_resolver;
static tflite::MicroInterpreter*                      s_interp = nullptr;
static TfLiteTensor*                                  s_in  = nullptr;
static TfLiteTensor*                                  s_out = nullptr;

static int tensor_elems(const TfLiteTensor* t) {
    int n = 1;
    for (int i = 0; i < t->dims->size; ++i) n *= t->dims->data[i];
    return n;
}

bool init() {
#ifdef MODEL_DATA_PLACEHOLDER
    LOGE(MOD, "model_data.h is still the placeholder: run xxd -i model.tflite");
    return false;
#endif
    // NOTE: do not call tflite::InitializeTarget() here. In the Arduino port it
    // runs Serial.begin(9600) and then waits up to 4 s for a USB host
    // (while (!Serial)): on a bracelet powered by a power bank that is a 4 s
    // boot stall. Serial is already set up by main.cpp; DebugLog() uses it.

    const tflite::Model* m = tflite::GetModel(g_model_data);
    if (m->version() != TFLITE_SCHEMA_VERSION) {
        LOGE(MOD, "schema %lu, library expects %d", (unsigned long)m->version(), TFLITE_SCHEMA_VERSION);
        return false;
    }

    MODEL_REGISTER_OPS(s_resolver);

    static tflite::MicroInterpreter interp(m, s_resolver, s_arena, sizeof(s_arena));
    if (interp.AllocateTensors() != kTfLiteOk) {
        LOGE(MOD, "AllocateTensors failed (missing op in model_ops.h or arena too small)");
        return false;
    }
    s_interp = &interp;
    s_in  = interp.input(0);
    s_out = interp.output(0);

    const int need = contract::WINDOW_LEN * contract::CHANNELS;
    if (tensor_elems(s_in) != need) {
        LOGE(MOD, "input has %d elements, contract says %d ([1,%u,%u])", tensor_elems(s_in), need,
             contract::WINDOW_LEN, contract::CHANNELS);
        return false;
    }
    if (s_in->type != kTfLiteInt8 && s_in->type != kTfLiteFloat32) {
        LOGE(MOD, "unsupported input type %d", (int)s_in->type);
        return false;
    }
    const int out_n = tensor_elems(s_out);
    if (contract::OUTPUT_IS_SOFTMAX ? out_n != contract::NUM_CLASSES : out_n != 1) {
        LOGE(MOD, "output has %d elements, contract expects %d", out_n,
             contract::OUTPUT_IS_SOFTMAX ? contract::NUM_CLASSES : 1);
        return false;
    }

    const size_t used = interp.arena_used_bytes();
    LOGI(MOD, "TFLM ready: arena %u / %u B used (shrink to ~%u), in scale %.6f zp %ld, out scale %.6f zp %ld",
         (unsigned)used, (unsigned)sizeof(s_arena), (unsigned)(used * 12 / 10),
         (double)s_in->params.scale, (long)s_in->params.zero_point,
         (double)s_out->params.scale, (long)s_out->params.zero_point);
    return true;
}

// Preprocessing: normalise per channel, then quantise with the tensor's own
// scale / zero_point (read at runtime, never hard-coded). Layout t * 6 + c.
static void fill_input(const Window& w) {
    for (uint16_t t = 0; t < contract::WINDOW_LEN; ++t) {
        float x[contract::CHANNELS];
        for (uint8_t c = 0; c < contract::CHANNELS; ++c) x[c] = w[t][c];
        prep::normalize(x);
        for (uint8_t c = 0; c < contract::CHANNELS; ++c) {
            const int idx = t * contract::CHANNELS + c;
            if (s_in->type == kTfLiteInt8)
                s_in->data.int8[idx] = prep::quantize(x[c], s_in->params.scale, s_in->params.zero_point);
            else
                s_in->data.f[idx] = x[c];
        }
    }
}

bool quantize_input(const Window& w, int8_t* out, size_t n) {
    if (!s_interp || s_in->type != kTfLiteInt8 || n < (size_t)contract::WINDOW_LEN * contract::CHANNELS)
        return false;
    fill_input(w);
    memcpy(out, s_in->data.int8, (size_t)contract::WINDOW_LEN * contract::CHANNELS);
    return true;
}

const char* backend_name() { return "tflite-micro"; }

size_t arena_used_bytes() { return s_interp ? s_interp->arena_used_bytes() : 0; }

Output run(const Window& w) {
    Output o;
    if (!s_interp) return o;

    fill_input(w);

    const int64_t t0 = esp_timer_get_time();
    const TfLiteStatus st = s_interp->Invoke();
    o.infer_us = (uint32_t)(esp_timer_get_time() - t0);
    if (st != kTfLiteOk) {
        LOGE(MOD, "Invoke failed");
        return o;
    }

    const int idx = contract::OUTPUT_IS_SOFTMAX ? contract::FALL_CLASS_INDEX : 0;
    if (s_out->type == kTfLiteInt8) {
        o.quantized = true;
        o.q_fall = s_out->data.int8[idx];
        o.p_fall = prep::dequantize(o.q_fall, s_out->params.scale, s_out->params.zero_point);
    } else {
        o.p_fall = s_out->data.f[idx];
    }
    if (o.p_fall < 0.0f) o.p_fall = 0.0f;
    if (o.p_fall > 1.0f) o.p_fall = 1.0f;
    o.ok = true;
    return o;
}

}  // namespace model

#endif  // MODEL_BACKEND_TFLM
