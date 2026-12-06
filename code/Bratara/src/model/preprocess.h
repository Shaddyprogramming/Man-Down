// =============================================================================
//  preprocess.h  -  Identical preprocessing to the training script
// -----------------------------------------------------------------------------
//  The main risk is not inference code but a mismatch between training and
//  on-board preprocessing. Everything that touches the numbers lives here:
//    1. axis remap + sign (cfg::tag::AXIS_SRC / AXIS_SIGN)
//    2. LSB -> g and dps (2048 LSB/g, 16.4 LSB/dps)
//    3. per-channel normalisation (contract::NORM_MEAN / NORM_STD)
//    4. int8 quantisation q = round(x / scale) + zero_point, clamped [-128, 127]
// =============================================================================
#pragma once

#include <stdint.h>

namespace prep {

// raw (sensor frame, LSB) -> out (dataset frame, g / dps)
void raw_to_physical(const int16_t raw[6], float out[6]);

// In place: x[c] = (x[c] - mean[c]) / std[c]
void normalize(float x[6]);

int8_t quantize(float x, float scale, int32_t zero_point);
float  dequantize(int8_t q, float scale, int32_t zero_point);

// Peak |a| of a raw window, in mg (reported in FALL.peak_mg).
uint16_t peak_mg(const int16_t (*raw)[6], uint16_t n);

}  // namespace prep
