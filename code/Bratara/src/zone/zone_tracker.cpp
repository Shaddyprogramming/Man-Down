// =============================================================================
//  zone_tracker.cpp
// =============================================================================
#include "zone_tracker.h"

#include <math.h>

namespace zone {

namespace cz = cfg::zone;

void ZoneTracker::begin() {
    count_ = 0;
    for (size_t i = 0; i < cfg::NUM_ANCHORS && count_ < MAX_ANCHORS; ++i)
        slots_[count_++] = Slot{cfg::ANCHORS[i].id, cfg::ANCHORS[i].zone, cfg::ANCHORS[i].rssi_offset_db, 0, {}};
    if (cfg::CENTRAL_ANCHOR_ZONE != proto::ZONE_UNKNOWN && count_ < MAX_ANCHORS)
        slots_[count_++] = Slot{proto::NODE_CENTRAL, cfg::CENTRAL_ANCHOR_ZONE, cfg::CENTRAL_ANCHOR_OFFSET_DB, 0, {}};
    current_ = proto::ZONE_UNKNOWN;
    hist_head_ = hist_count_ = 0;
}

void ZoneTracker::on_rssi(uint8_t node_id, int8_t rssi, uint32_t now) {
    if (rssi == 0) return;   // no RSSI available for this frame
    for (uint8_t i = 0; i < count_; ++i) {
        if (slots_[i].node != node_id) continue;
        // Back after a silence: start the filter again from this sample
        // (the old estimate belongs to another position).
        if (slots_[i].kf.ready && (uint32_t)(now - slots_[i].last_ms) >= cz::HEARD_TIMEOUT_MS)
            slots_[i].kf.ready = false;
        slots_[i].kf.update((float)rssi, cz::KALMAN_Q, cz::KALMAN_R);
        slots_[i].last_ms = now;
        return;
    }
}

bool ZoneTracker::anchor_heard(uint8_t i, uint32_t now) const {
    return i < count_ && slots_[i].kf.ready && (uint32_t)(now - slots_[i].last_ms) < cz::HEARD_TIMEOUT_MS;
}

float ZoneTracker::anchor_score(uint8_t i) const {
    return i < count_ ? slots_[i].kf.x + (float)slots_[i].offset : -INFINITY;
}

float ZoneTracker::zone_score(uint8_t zone, uint32_t now, bool* heard) const {
    float best = -INFINITY;
    *heard = false;
    for (uint8_t i = 0; i < count_; ++i) {
        if (slots_[i].zone != zone || !anchor_heard(i, now)) continue;
        *heard = true;
        best = fmaxf(best, anchor_score(i));
    }
    return best;
}

void ZoneTracker::tick(uint32_t now) {
    // strongest heard anchor -> candidate zone
    uint8_t cand = proto::ZONE_UNKNOWN;
    float cand_score = -INFINITY;
    for (uint8_t i = 0; i < count_; ++i) {
        if (!anchor_heard(i, now)) continue;
        const float s = anchor_score(i);
        if (s > cand_score) {
            cand_score = s;
            cand = slots_[i].zone;
        }
    }

    if (cand == proto::ZONE_UNKNOWN) {
        current_ = proto::ZONE_UNKNOWN;            // nothing heard
    } else if (current_ == proto::ZONE_UNKNOWN || cand == current_) {
        current_ = cand;
    } else {
        bool cur_heard = false;
        const float cur_score = zone_score(current_, now, &cur_heard);
        if (!cur_heard || cand_score >= cur_score + cz::HYSTERESIS_DB) current_ = cand;
    }

    hist_zone_[hist_head_] = current_;
    hist_ms_[hist_head_] = now;
    hist_head_ = (uint16_t)((hist_head_ + 1) % HIST);
    if (hist_count_ < HIST) hist_count_++;
}

uint8_t ZoneTracker::majority(uint32_t t_from, uint32_t t_to) const {
    uint8_t votes[256] = {};
    uint8_t best = proto::ZONE_UNKNOWN, best_votes = 0;
    // oldest -> newest, so on a tie the most recent zone wins
    for (uint16_t k = 0; k < hist_count_; ++k) {
        const uint16_t i = (uint16_t)((hist_head_ + HIST - hist_count_ + k) % HIST);
        const uint32_t t = hist_ms_[i];
        if ((int32_t)(t - t_from) < 0 || (int32_t)(t - t_to) > 0) continue;
        const uint8_t z = hist_zone_[i];
        if (z == proto::ZONE_UNKNOWN) continue;
        if (++votes[z] >= best_votes) {
            best_votes = votes[z];
            best = z;
        }
    }
    return best;
}

uint8_t ZoneTracker::before_impact(uint32_t t_detect) const {
    const uint8_t z = majority(t_detect - cz::PRE_IMPACT_FROM_MS, t_detect - cz::PRE_IMPACT_TO_MS);
    return z != proto::ZONE_UNKNOWN ? z : current_;
}

}  // namespace zone
