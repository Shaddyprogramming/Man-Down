// =============================================================================
//  sample_ring.cpp
// =============================================================================
#include "sample_ring.h"

SampleRing g_imu_ring;

void SampleRing::push(const ImuSample& s) {
    portENTER_CRITICAL(&mux_);
    buf_[total_ % CAPACITY] = s;
    total_ = total_ + 1;
    portEXIT_CRITICAL(&mux_);
}

uint32_t SampleRing::total() const {
    portENTER_CRITICAL(&mux_);
    const uint32_t t = total_;
    portEXIT_CRITICAL(&mux_);
    return t;
}

bool SampleRing::copy_last(ImuSample* out, uint16_t n) const {
    if (n > CAPACITY) return false;
    portENTER_CRITICAL(&mux_);
    const uint32_t t = total_;
    if (t < n) {
        portEXIT_CRITICAL(&mux_);
        return false;
    }
    const uint32_t start = t - n;
    for (uint16_t i = 0; i < n; ++i) out[i] = buf_[(start + i) % CAPACITY];
    portEXIT_CRITICAL(&mux_);
    return true;
}

uint16_t SampleRing::copy_from(uint32_t from, ImuSample* out, uint16_t max, uint32_t* skipped) const {
    portENTER_CRITICAL(&mux_);
    const uint32_t t = total_;
    const uint32_t oldest = t > CAPACITY ? t - CAPACITY : 0;
    uint32_t lost = 0;
    if (from < oldest) {
        lost = oldest - from;
        from = oldest;
    }
    uint16_t n = 0;
    while (from < t && n < max) out[n++] = buf_[(from++) % CAPACITY];
    portEXIT_CRITICAL(&mux_);
    if (skipped) *skipped = lost;
    return n;
}
