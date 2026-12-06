// =============================================================================
//  pulse.h  -  pulsesensor.com analog sensor: worn detection + bpm (pure logic)
// -----------------------------------------------------------------------------
//  The sensor is designed for a fingertip, not a wrist: we only rely on it for
//  worn / not worn and for the post-fall confirmation, never for continuous
//  heart-rate monitoring.
//
//  worn = DC level inside [WORN_DC_MIN, WORN_DC_MAX] mV
//         AND peak-to-peak of the AC part inside [WORN_AC_MIN, WORN_AC_MAX]
//         over the last 4 s (4 x 1 s min/max blocks)
//  bpm  = rising crossings of an adaptive threshold, median of the last
//         intervals; computed only when worn and the hand is still
//         (activity_mg < BPM_MAX_ACTIVITY_MG), otherwise 0 (= invalid).
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"

class PulseProcessor {
public:
    void    add_sample(uint16_t mv, uint32_t now);
    bool    worn() const { return worn_; }
    uint8_t bpm(uint16_t activity_mg, uint32_t now) const;

    uint16_t dc_mv() const { return (uint16_t)dc_; }
    uint16_t ac_pp_mv() const { return ac_pp_; }

private:
    static constexpr uint8_t BLOCKS = cfg::tag::WORN_BLOCKS;
    static constexpr uint8_t IBI_N  = cfg::tag::BPM_AVG_BEATS;

    void close_block(uint32_t now);
    void detect_beat(uint32_t now);

    bool     init_ = false;
    float    dc_ = 0.0f;
    float    lp_ = 0.0f;

    float    blk_min_[BLOCKS] = {};
    float    blk_max_[BLOCKS] = {};
    float    cur_min_ = 0.0f, cur_max_ = 0.0f;
    uint8_t  blk_idx_ = 0;
    uint8_t  blk_count_ = 0;
    uint32_t blk_t0_ = 0;
    uint16_t ac_pp_ = 0;
    bool     worn_ = false;

    bool     above_ = false;
    uint32_t last_beat_ = 0;
    bool     have_beat_ = false;
    uint16_t ibi_[IBI_N] = {};
    uint8_t  ibi_count_ = 0;
    uint8_t  ibi_idx_ = 0;
};
