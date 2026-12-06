// =============================================================================
//  equivalence_test.cpp
// -----------------------------------------------------------------------------
//  Native network (default):
//    1. the notebook's float code (fall_detector.h) on its 8 test windows,
//       within 1e-3 of the notebook: the export and the C3 math are right
//    2. the fixed-point engine on the same windows, within NATIVE_TOLERANCE_P
//    3. the test recording through the fixed-point engine AND the firmware's
//       decision rule (FallDecision): the alarm must fire on the notebook's sample
//    + time per window for both, on this chip
//
//  TFLM: two checks per window, so a failure says WHERE the difference is:
//    1. preprocessing: the 300 int8 inputs must equal Python's byte for byte
//    2. output: int8 fall output within +-EQ_TOLERANCE_LSB of Python's
// =============================================================================
#include "equivalence_test.h"

#include <stdlib.h>

#include "config.h"
#include "log.h"
#include "model.h"

namespace equivalence {

static const char* MOD = "EQUIV";

#if MODEL_BACKEND == MODEL_BACKEND_NATIVE && defined(RUN_EQUIVALENCE_TEST)
}  // namespace equivalence

#include <esp_timer.h>
#include <math.h>

#include "fall_net_q.h"
#include "infer/decision.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "fall_detector.h"
#include "fall_test_data.h"
#pragma GCC diagnostic pop

namespace equivalence {

static FallDetector s_reference;   // the notebook's float implementation (test build only)

bool run() {
    bool all = true;
    int ref_ok = 0, fix_ok = 0;
    int64_t ref_us = 0, fix_us = 0;
    mdlog::line("# idx notebook float(ref) fixed  |fixed-notebook|  result");
    for (int i = 0; i < FALL_TEST_WINDOWS; ++i) {
        const float* w = &FALL_TEST_WINDOW_DATA[i][0][0];
        int64_t t0 = esp_timer_get_time();
        const float r = s_reference.predict(w);
        ref_us += esp_timer_get_time() - t0;
        t0 = esp_timer_get_time();
        const float q = fallnet::predict(w);
        fix_us += esp_timer_get_time() - t0;

        const bool r_ok = fabsf(r - FALL_TEST_EXPECTED[i]) <= cfg::tag::NATIVE_REF_TOLERANCE_P;
        const bool q_ok = fabsf(q - FALL_TEST_EXPECTED[i]) <= cfg::tag::NATIVE_TOLERANCE_P;
        ref_ok += r_ok;
        fix_ok += q_ok;
        mdlog::line("EQ,%d,%.6f,%.6f,%.6f,%.6f,%s", i, (double)FALL_TEST_EXPECTED[i], (double)r, (double)q,
                    (double)fabsf(q - FALL_TEST_EXPECTED[i]), (r_ok && q_ok) ? "PASS" : "FAIL");
    }

    // The recording, windows every FALL_STEP samples, through the firmware's
    // decision rule (sample i is at i * 40 ms).
    static float win[FALL_WINDOW][6];
    FallDecision decision;
    long alarm_at = -1;
    for (int n = FALL_WINDOW; n <= FALL_TEST_RECORDING_LENGTH && alarm_at < 0; n += FALL_STEP) {
        for (int t = 0; t < FALL_WINDOW; ++t)
            for (int c = 0; c < 6; ++c) win[t][c] = FALL_TEST_RECORDING[n - FALL_WINDOW + t][c];
        const float p = fallnet::predict(&win[0][0]);
        if (decision.update(p, (uint32_t)(n - 1) * cfg::tag::SAMPLE_PERIOD_MS, true)) alarm_at = n - 1;
    }

    LOGI(MOD, "notebook float code on this chip: %d/%d windows within %.4f, %lld us per window", ref_ok,
         FALL_TEST_WINDOWS, (double)cfg::tag::NATIVE_REF_TOLERANCE_P, ref_us / FALL_TEST_WINDOWS);
    LOGI(MOD, "fixed-point engine: %d/%d windows within %.4f, %lld us per window (budget %lu us)", fix_ok,
         FALL_TEST_WINDOWS, (double)cfg::tag::NATIVE_TOLERANCE_P, fix_us / FALL_TEST_WINDOWS,
         (unsigned long)cfg::tag::INFER_BUDGET_US);
    LOGI(MOD, "test recording: alarm at sample %ld, notebook %d", alarm_at, FALL_TEST_RECORDING_ALARM);

    all = ref_ok == FALL_TEST_WINDOWS && fix_ok == FALL_TEST_WINDOWS && alarm_at == FALL_TEST_RECORDING_ALARM;
    if (fix_us / FALL_TEST_WINDOWS > (int64_t)cfg::tag::INFER_BUDGET_US) {
        LOGE(MOD, "inference slower than one stride: windows will be skipped");
        all = false;
    }
    if (all) LOGI(MOD, "PASSED");
    else LOGE(MOD, "FAILED: re-export the network from the notebook, check fall_model.h");
    return all;
}

#elif MODEL_BACKEND == MODEL_BACKEND_NATIVE

bool run() {
    LOGW(MOD, "build the bratara_equiv environment to run the network self-test");
    return false;
}

#else  // TFLM / EI / STUB

}  // namespace equivalence
#include "test_windows.h"
namespace equivalence {

bool run() {
#if EQ_NUM_WINDOWS == 0
    LOGW(MOD, "no test windows: generate test_windows.h with tools/equivalence_test.py");
    return false;
#else
    static int8_t q_in[contract::WINDOW_LEN * contract::CHANNELS];
    constexpr int N_IN = contract::WINDOW_LEN * contract::CHANNELS;
    int pass = 0, input_ok = 0, input_checked = 0;

    mdlog::line("# idx label input_diff expected_q board_q expected_p board_p out_diff result");
    for (int i = 0; i < EQ_NUM_WINDOWS; ++i) {
        // ---- 1. preprocessing, byte for byte
        int in_bad = -1, in_max = 0;
#if EQ_HAS_INPUT
        if (model::quantize_input(EQ_WINDOWS[i], q_in, sizeof(q_in))) {
            in_bad = 0;
            for (int k = 0; k < N_IN; ++k) {
                const int d = abs((int)q_in[k] - (int)EQ_EXPECTED_INPUT[i][k]);
                if (d) in_bad++;
                if (d > in_max) in_max = d;
            }
            input_checked++;
            if (in_bad == 0) input_ok++;
        }
#endif
        // ---- 2. model output
        const model::Output o = model::run(EQ_WINDOWS[i]);
        bool ok;
        int diff;
        if (o.quantized) {
            diff = abs((int)o.q_fall - (int)EQ_EXPECTED_Q[i]);
            ok = o.ok && diff <= cfg::tag::EQ_TOLERANCE_LSB;
        } else {
            const float d = o.p_fall - EQ_EXPECTED_P[i];
            diff = (int)(d * 1000.0f);
            ok = o.ok && d <= cfg::tag::EQ_TOLERANCE_P && d >= -cfg::tag::EQ_TOLERANCE_P;
        }
        ok = ok && in_bad <= 0;
        if (ok) pass++;
        mdlog::line("EQ,%d,%u,%d/%d,%d,%d,%.4f,%.4f,%d,%s", i, EQ_LABEL[i], in_bad < 0 ? 0 : in_bad, in_max,
                    EQ_EXPECTED_Q[i], o.q_fall, (double)EQ_EXPECTED_P[i], (double)o.p_fall, diff,
                    ok ? "PASS" : "FAIL");
    }

    const bool all = pass == EQ_NUM_WINDOWS;
    if (input_checked) {
        if (input_ok == input_checked)
            LOGI(MOD, "preprocessing IDENTICAL to Python on %d/%d windows (300 int8 inputs each)", input_ok,
                 input_checked);
        else
            LOGE(MOD, "preprocessing DIFFERS on %d/%d windows: check units (g, dps), axis order/signs, "
                      "NORM_MEAN/NORM_STD", input_checked - input_ok, input_checked);
    }
    if (all) {
        LOGI(MOD, "PASSED: %d/%d windows within +-%d LSB", pass, EQ_NUM_WINDOWS, cfg::tag::EQ_TOLERANCE_LSB);
    } else if (input_checked && input_ok == input_checked) {
        LOGE(MOD, "FAILED: %d/%d windows match, but the inputs are identical: the difference comes from the "
                  "TFLM kernels of the library, not from preprocessing (see README, stage 3)",
             pass, EQ_NUM_WINDOWS);
    } else {
        LOGE(MOD, "FAILED: %d/%d windows match. Check units, axis order, normalisation.", pass, EQ_NUM_WINDOWS);
    }
    return all;
#endif
}

#endif

}  // namespace equivalence
