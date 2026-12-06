// =============================================================================
//  pulse.cpp
// =============================================================================
#include "pulse.h"

#include <string.h>

namespace ct = cfg::tag;

static constexpr uint32_t BLOCK_MS = ct::WORN_WINDOW_MS / ct::WORN_BLOCKS;
static constexpr uint32_t MS_PER_MIN = 60000;

void PulseProcessor::close_block(uint32_t now) {
    blk_min_[blk_idx_] = cur_min_;
    blk_max_[blk_idx_] = cur_max_;
    blk_idx_ = (uint8_t)((blk_idx_ + 1) % BLOCKS);
    if (blk_count_ < BLOCKS) blk_count_++;
    blk_t0_ = now;
    cur_min_ = cur_max_ = lp_;

    float lo = blk_min_[0], hi = blk_max_[0];
    for (uint8_t i = 1; i < blk_count_; ++i) {
        if (blk_min_[i] < lo) lo = blk_min_[i];
        if (blk_max_[i] > hi) hi = blk_max_[i];
    }
    const float pp = hi - lo;
    ac_pp_ = pp < 0 ? 0 : (pp > 65535.0f ? 65535 : (uint16_t)pp);

    const bool dc_ok = dc_ >= ct::WORN_DC_MIN_MV && dc_ <= ct::WORN_DC_MAX_MV;
    const bool ac_ok = ac_pp_ >= ct::WORN_AC_MIN_MV && ac_pp_ <= ct::WORN_AC_MAX_MV;
    worn_ = blk_count_ >= BLOCKS && dc_ok && ac_ok;
}

void PulseProcessor::detect_beat(uint32_t now) {
    // Adaptive threshold: a fraction of the half peak-to-peak amplitude.
    const float thr = ct::BEAT_THRESHOLD_FRAC * (ac_pp_ * 0.5f);
    if (!above_ && lp_ > thr && thr > 0.0f) {
        above_ = true;
        if (have_beat_ && (uint32_t)(now - last_beat_) < ct::BEAT_REFRACTORY_MS) return;
        if (have_beat_) {
            const uint32_t ibi = now - last_beat_;
            if (ibi >= MS_PER_MIN / ct::BPM_MAX && ibi <= MS_PER_MIN / ct::BPM_MIN) {
                ibi_[ibi_idx_] = (uint16_t)ibi;
                ibi_idx_ = (uint8_t)((ibi_idx_ + 1) % IBI_N);
                if (ibi_count_ < IBI_N) ibi_count_++;
            }
        }
        last_beat_ = now;
        have_beat_ = true;
    } else if (above_ && lp_ < 0.0f) {
        above_ = false;   // hysteresis: re-arm below the DC line
    }
}

void PulseProcessor::add_sample(uint16_t mv, uint32_t now) {
    if (!init_) {
        dc_ = mv;
        lp_ = 0.0f;
        cur_min_ = cur_max_ = 0.0f;
        blk_t0_ = now;
        init_ = true;
    }
    dc_ += ct::PULSE_DC_ALPHA * ((float)mv - dc_);
    const float ac = (float)mv - dc_;
    lp_ += ct::PULSE_LP_ALPHA * (ac - lp_);

    if (lp_ < cur_min_) cur_min_ = lp_;
    if (lp_ > cur_max_) cur_max_ = lp_;
    if ((uint32_t)(now - blk_t0_) >= BLOCK_MS) close_block(now);

    detect_beat(now);
}

uint8_t PulseProcessor::bpm(uint16_t activity_mg, uint32_t now) const {
    if (!worn_ || activity_mg >= ct::BPM_MAX_ACTIVITY_MG) return 0;
    if (!have_beat_ || (uint32_t)(now - last_beat_) > ct::BPM_STALE_MS) return 0;
    if (ibi_count_ < 3) return 0;

    // median of the stored intervals (tiny insertion sort)
    uint16_t s[IBI_N];
    memcpy(s, ibi_, sizeof(uint16_t) * ibi_count_);
    for (uint8_t i = 1; i < ibi_count_; ++i) {
        const uint16_t v = s[i];
        int8_t j = (int8_t)(i - 1);
        while (j >= 0 && s[j] > v) {
            s[j + 1] = s[j];
            --j;
        }
        s[j + 1] = v;
    }
    const uint16_t med = s[ibi_count_ / 2];
    const uint32_t b = MS_PER_MIN / med;
    return (b < ct::BPM_MIN || b > ct::BPM_MAX) ? 0 : (uint8_t)b;
}
