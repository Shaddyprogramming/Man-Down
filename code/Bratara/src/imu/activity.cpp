// =============================================================================
//  activity.cpp
// =============================================================================
#include "activity.h"

#include <math.h>

uint16_t ActivityMeter::magnitude_mg(const int16_t raw[6]) {
    const float ax = raw[0], ay = raw[1], az = raw[2];
    const float g = sqrtf(ax * ax + ay * ay + az * az) / cfg::tag::ACC_LSB_PER_G;
    const float mg = g * 1000.0f;
    return mg > 65535.0f ? 65535 : (uint16_t)(mg + 0.5f);
}

uint16_t ActivityMeter::add(const int16_t raw[6]) {
    const uint16_t m = magnitude_mg(raw);
    mag_mg_[idx_] = m;
    idx_ = (uint16_t)((idx_ + 1) % N);
    if (count_ < N) count_++;

    float mean = 0;
    for (uint16_t i = 0; i < count_; ++i) mean += mag_mg_[i];
    mean /= count_;
    float var = 0;
    for (uint16_t i = 0; i < count_; ++i) {
        const float d = mag_mg_[i] - mean;
        var += d * d;
    }
    var /= count_;
    const float sd = sqrtf(var);
    activity_mg_ = sd > 65535.0f ? 65535 : (uint16_t)(sd + 0.5f);
    return m;
}
