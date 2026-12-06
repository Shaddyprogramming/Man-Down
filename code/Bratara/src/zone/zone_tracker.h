// =============================================================================
//  zone_tracker.h  -  Which store zone is the bracelet in? (pure logic)
// -----------------------------------------------------------------------------
//  Built from the useful parts of the team's localizare.h, with English names:
//    * 1D Kalman filter per anchor on the RSSI (smooths fast fading)
//    * a history of the decisions, to recover the zone BEFORE an impact
//      (on the floor the body blocks the signal and the zone would jump)
//  Trilateration (x, y) was left out on purpose: in a small store RSSI errors
//  are as large as the store. "Strongest anchor wins" is far more robust.
//
//  Decision every TICK_MS: score of an anchor = filtered RSSI + its offset;
//  zone score = best anchor of that zone. The current zone only changes when
//  another zone is HYSTERESIS_DB stronger (or the current one is not heard).
//
//  localizare.h ports ideas from "indoor-positioning-trilateration"
//  (MIT License, Copyright (c) 2024 Alvis): see NOTICE in this folder.
// =============================================================================
#pragma once

#include <stdint.h>

#include "config.h"
#include "protocol.h"

namespace zone {

// RSSI smoothing (F = H = 1). Same equations as localizare.h kalman_update().
struct Kalman1D {
    float x = 0.0f;
    float p = 1000.0f;
    bool  ready = false;

    float update(float z, float q, float r) {
        if (!ready) {
            x = z;
            p = r;
            ready = true;
            return x;
        }
        p += q;
        const float k = p / (p + r);
        x += k * (z - x);
        p *= (1.0f - k);
        return x;
    }
};

class ZoneTracker {
public:
    // Anchors = cfg::ANCHORS (+ the central when CENTRAL_ANCHOR_ZONE != 0).
    void begin();

    // One received frame from an anchor (BEACON) or from the central.
    // Frames from other nodes are ignored.
    void on_rssi(uint8_t node_id, int8_t rssi, uint32_t now);

    // Every TICK_MS: decide the zone, append it to the history.
    void tick(uint32_t now);

    uint8_t current() const { return current_; }

    // Most frequent known zone in the history between [t_from, t_to]
    // (ties: the most recent). ZONE_UNKNOWN if nothing was known then.
    uint8_t majority(uint32_t t_from, uint32_t t_to) const;

    // Zone before an impact detected at t_detect (pre-impact look-back,
    // falls back to the current zone).
    uint8_t before_impact(uint32_t t_detect) const;

    // Diagnostics / calibration
    uint8_t anchor_count() const { return count_; }
    uint8_t anchor_node(uint8_t i) const { return slots_[i].node; }
    bool    anchor_heard(uint8_t i, uint32_t now) const;
    float   anchor_score(uint8_t i) const;   // filtered RSSI + offset

private:
    static constexpr uint8_t MAX_ANCHORS = cfg::NUM_ANCHORS + 1;   // + central
    static constexpr uint16_t HIST = cfg::zone::HISTORY_LEN;

    struct Slot {
        uint8_t  node;
        uint8_t  zone;
        int8_t   offset;
        uint32_t last_ms;
        Kalman1D kf;
    };

    float zone_score(uint8_t zone, uint32_t now, bool* heard) const;

    Slot     slots_[MAX_ANCHORS] = {};
    uint8_t  count_ = 0;
    uint8_t  current_ = proto::ZONE_UNKNOWN;
    uint8_t  hist_zone_[HIST] = {};
    uint32_t hist_ms_[HIST] = {};
    uint16_t hist_head_ = 0;
    uint16_t hist_count_ = 0;
};

}  // namespace zone
