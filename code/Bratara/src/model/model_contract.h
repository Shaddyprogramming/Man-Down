// =============================================================================
//  model_contract.h  -  The contract between training (Python) and firmware
// -----------------------------------------------------------------------------
//  Delivered network: networks/FallDetectorESP32 (train_fall_detector.ipynb,
//  exported 2026-12-05). Its header fall_model.h is the source of truth; the
//  native backend static_asserts the values below against it.
//
//  Field                          Value (native network)
//  -----------------------------  -------------------------------------------
//  delivered format               plain C++ float CNN (fall_model.h + fall_detector.h)
//  sample rate                    25 Hz
//  window / stride                80 samples (3.2 s) / 5 samples (0.2 s)
//  axes and order                 ax ay az gx gy gz (+ |a|, |g| computed inside)
//  units                          g (gravity included) and deg/s
//  normalisation                  per channel, 8 channels, values in fall_model.h
//  output                         fall probability (softmax of 2 classes)
//  decision rule                  p >= 0.91 in 2 consecutive windows
//  sensor placement               LEFT wrist, any orientation (mirror = right wrist!)
//  test data                      8 windows + 1 recording (fall_test_data.h)
//
//  MODEL_CONTRACT_CONFIRMED only gates the TFLM / Edge Impulse backends, whose
//  6-channel normalisation below is still a placeholder (no .tflite delivered).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"

#ifndef MODEL_CONTRACT_CONFIRMED
#define MODEL_CONTRACT_CONFIRMED 0
#endif

namespace contract {

inline constexpr uint32_t SAMPLE_HZ   = 25;
inline constexpr uint16_t WINDOW_LEN  = 80;
inline constexpr uint16_t STRIDE      = 5;
inline constexpr uint8_t  CHANNELS    = 6;    // ax ay az gx gy gz

// ---- TFLM / Edge Impulse only (no .tflite delivered yet) -------------------
// Per-channel normalisation x' = (x - MEAN) / STD, in g and dps.
inline constexpr float NORM_MEAN[CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
inline constexpr float NORM_STD[CHANNELS]  = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
inline constexpr uint8_t NUM_CLASSES       = 2;    // [ADL, fall]
inline constexpr uint8_t FALL_CLASS_INDEX  = 1;
inline constexpr bool    OUTPUT_IS_SOFTMAX = true; // false: single sigmoid output
inline constexpr bool    DATASET_DECIMATED = false;
inline constexpr size_t  ARENA_BYTES = 40 * 1024;  // TFLM arena: shrink to used + 20 %

static_assert(SAMPLE_HZ == cfg::tag::SAMPLE_HZ, "IMU rate must match the training rate");
static_assert(WINDOW_LEN == cfg::tag::WINDOW_SAMPLES, "window length mismatch");
static_assert(STRIDE == cfg::tag::INFER_STRIDE, "stride mismatch");
static_assert(WINDOW_LEN <= cfg::tag::RING_SAMPLES, "the IMU ring must hold one window");
static_assert(FALL_CLASS_INDEX < NUM_CLASSES || !OUTPUT_IS_SOFTMAX, "fall class index");

}  // namespace contract
