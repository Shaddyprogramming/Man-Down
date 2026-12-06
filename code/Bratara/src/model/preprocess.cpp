// =============================================================================
//  preprocess.cpp
// =============================================================================
#include "preprocess.h"

#include <math.h>

#include "config.h"
#include "imu/activity.h"
#include "model_contract.h"

namespace prep {

namespace ct = cfg::tag;

void raw_to_physical(const int16_t raw[6], float out[6]) {
    for (int i = 0; i < 6; ++i) {
        const float v = (float)ct::AXIS_SIGN[i] * (float)raw[ct::AXIS_SRC[i]];
        // channels 0..2 accel (g), 3..5 gyro (dps); AXIS_SRC never mixes the two
        out[i] = (i < 3) ? v / ct::ACC_LSB_PER_G : v / ct::GYRO_LSB_PER_DPS;
    }
}

void normalize(float x[6]) {
    for (int c = 0; c < 6; ++c) x[c] = (x[c] - contract::NORM_MEAN[c]) / contract::NORM_STD[c];
}

int8_t quantize(float x, float scale, int32_t zero_point) {
    int32_t q = (int32_t)lroundf(x / scale) + zero_point;
    if (q < -128) q = -128;
    if (q > 127) q = 127;
    return (int8_t)q;
}

float dequantize(int8_t q, float scale, int32_t zero_point) {
    return ((int32_t)q - zero_point) * scale;
}

uint16_t peak_mg(const int16_t (*raw)[6], uint16_t n) {
    uint16_t peak = 0;
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t m = ActivityMeter::magnitude_mg(raw[i]);
        if (m > peak) peak = m;
    }
    return peak;
}

// Accel channels must come from accel axes, gyro from gyro axes.
static_assert(ct::AXIS_SRC[0] < 3 && ct::AXIS_SRC[1] < 3 && ct::AXIS_SRC[2] < 3, "accel map");
static_assert(ct::AXIS_SRC[3] >= 3 && ct::AXIS_SRC[4] >= 3 && ct::AXIS_SRC[5] >= 3, "gyro map");

}  // namespace prep
