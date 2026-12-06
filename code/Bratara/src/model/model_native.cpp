// =============================================================================
//  model_native.cpp  -  Backend for the network delivered by the notebook
// -----------------------------------------------------------------------------
//  networks/FallDetectorESP32/fall_model.h, executed by the fixed-point port
//  (fall_net_q.cpp). The notebook's float code (fall_detector.h) is the
//  reference and runs in the equivalence test (bratara_equiv).
// =============================================================================
#include "model.h"

#if MODEL_BACKEND == MODEL_BACKEND_NATIVE

#include <Arduino.h>
#include <esp_timer.h>

#include "config.h"
#include "fall_net_q.h"
#include "log.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#include "fall_model.h"
#pragma GCC diagnostic pop

namespace model {

namespace ct = cfg::tag;
static const char* MOD = "MODEL";

// ---- the firmware's contract must be the network's contract ----------------
static_assert(contract::SAMPLE_HZ == FALL_SAMPLE_RATE_HZ, "IMU rate != network rate (fall_model.h)");
static_assert(contract::WINDOW_LEN == FALL_WINDOW, "window != FALL_WINDOW: update cfg_tag.h / model_contract.h");
static_assert(contract::STRIDE == FALL_STEP, "stride != FALL_STEP: update cfg_tag.h / model_contract.h");
static_assert(ct::CONSECUTIVE_HITS == FALL_CONSECUTIVE, "decision rule != FALL_CONSECUTIVE");
static_assert(ct::ACC_LSB_PER_G == 2048.0f && ct::GYRO_LSB_PER_DPS == 16.4f,
              "the network was trained with +-16 g / +-2000 dps");

// ---- axis mapping rules from the notebook -----------------------------------
// gyro uses the same x, y, z (and signs) as the accelerometer
static_assert(ct::AXIS_SRC[3] == ct::AXIS_SRC[0] + 3 && ct::AXIS_SRC[4] == ct::AXIS_SRC[1] + 3 &&
                  ct::AXIS_SRC[5] == ct::AXIS_SRC[2] + 3,
              "gyro axes must follow the accelerometer axes");
static_assert(ct::AXIS_SIGN[3] == ct::AXIS_SIGN[0] && ct::AXIS_SIGN[4] == ct::AXIS_SIGN[1] &&
                  ct::AXIS_SIGN[5] == ct::AXIS_SIGN[2],
              "gyro signs must follow the accelerometer signs");
// The mapping must be a rotation (determinant +1): an odd number of sign flips,
// or an odd permutation of the axes, mirrors the sensor (= a right-wrist device).
constexpr int permutation_sign(int a, int b, int c) {
    return (((a > b) + (a > c) + (b > c)) % 2 == 0) ? 1 : -1;   // even number of inversions: +1
}
static_assert(ct::AXIS_SIGN[0] * ct::AXIS_SIGN[1] * ct::AXIS_SIGN[2] *
                      permutation_sign(ct::AXIS_SRC[0], ct::AXIS_SRC[1], ct::AXIS_SRC[2]) == 1,
              "axis mapping mirrors the sensor: the network was trained on the LEFT wrist");

bool init() {
    const int64_t t0 = esp_timer_get_time();
    const bool ok = fallnet::init();
    if (!ok) {
        LOGE(MOD, "fall_model.h does not fit the fixed-point engine (layer sizes)");
        return false;
    }
    LOGI(MOD, "fall network ready: %u Hz, window %u (%.1f s), step %u, %u B RAM, prepared in %lld us",
         FALL_SAMPLE_RATE_HZ, FALL_WINDOW, FALL_WINDOW / (double)FALL_SAMPLE_RATE_HZ, FALL_STEP,
         (unsigned)fallnet::ram_bytes(), esp_timer_get_time() - t0);
    if (ct::P_FALL_THRESHOLD != FALL_THRESHOLD)
        LOGW(MOD, "threshold %.2f differs from the notebook's %.2f (tuned on purpose?)",
             (double)ct::P_FALL_THRESHOLD, (double)FALL_THRESHOLD);
    return true;
}

const char* backend_name() { return "native fall net (fixed-point)"; }
size_t arena_used_bytes() { return fallnet::ram_bytes(); }
bool quantize_input(const Window&, int8_t*, size_t) { return false; }

Output run(const Window& w) {
    Output o;
    const int64_t t0 = esp_timer_get_time();
    o.p_fall = fallnet::predict(&w[0][0]);
    o.infer_us = (uint32_t)(esp_timer_get_time() - t0);
    o.ok = true;
    return o;
}

}  // namespace model

#endif  // MODEL_BACKEND_NATIVE
