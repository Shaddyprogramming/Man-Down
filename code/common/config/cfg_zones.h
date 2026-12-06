// =============================================================================
//  cfg_zones.h  -  Store zones and the anchors that mark them
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  Zone localisation: every anchor (a small ESP32 on a USB charger) broadcasts
//  a BEACON twice a second. The bracelet filters the RSSI of each anchor and
//  the zone of the strongest one (with a hysteresis margin) is "its" zone.
//  At a fall it freezes the zone it was in a few seconds BEFORE the impact
//  (lying on the floor, the body blocks the signal). The central puts the zone
//  name in the ALARM, so the receiver shows e.g. "R3 Ion-Casa".
//
//  Placement (small store): one anchor per area, inside it, ~1.5-2 m high,
//  away from metal shelves where possible. Walls between zones help.
//  Calibrate: stand 1 m from each anchor and read its filtered RSSI in the
//  bracelet log ("[ZONE] ..."); set RSSI_OFFSET_DB so all anchors read alike.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace cfg {

struct ZoneInfo {
    uint8_t     id;        // 1.. (0 = unknown)
    const char* name;      // LCD text: ASCII, no diacritics, <= 12 characters
};

struct AnchorInfo {
    uint8_t id;            // node id 30..39 (the anchor finds its entry by MAC)
    uint8_t mac[6];        // fill from tools/mac_print
    uint8_t zone;          // ZoneInfo::id this anchor marks
    int8_t  rssi_offset_db;// added to its RSSI: evens out antennas / mounting
};

inline constexpr ZoneInfo ZONES[] = {
    // id  name (<= 12 chars)
    {  1,  "Casa"      },
    {  2,  "Raioane"   },
    {  3,  "Depozit"   },
};

// Current setup: the central (ESP8266, receptor_central) marks "Casa" (see
// CENTRAL_ANCHOR_ZONE below), an ESP32 anchor "Raioane", an ESP8266 anchor "Depozit".
inline constexpr AnchorInfo ANCHORS[] = {
    // id   MAC (placeholder - the anchor prints its own line)  zone  offset dB
    {  30,  {0x02, 0x00, 0x00, 0x00, 0x00, 0x1E},             2,    0 },   // ESP32 anchor
    {  31,  {0x02, 0x00, 0x00, 0x00, 0x00, 0x1F},             3,    0 },   // ESP8266 anchor
};

inline constexpr size_t NUM_ZONES   = sizeof(ZONES) / sizeof(ZONES[0]);
inline constexpr size_t NUM_ANCHORS = sizeof(ANCHORS) / sizeof(ANCHORS[0]);

// The central counts as an anchor too: the bracelet already hears its
// heartbeat every second. 0 = do not use it.
// The central transmits at full power (~20 dBm) while anchors use 8.5 dBm, so
// without the offset it would look ~12 dB closer than it is. Start at -12 and
// correct it on the calibration walk (1 m from it ~ 1 m from an anchor).
inline constexpr uint8_t CENTRAL_ANCHOR_ZONE      = 1;     // Casa
inline constexpr int8_t  CENTRAL_ANCHOR_OFFSET_DB = -12;

namespace zone {
// ---- anchors
inline constexpr uint32_t BEACON_PERIOD_MS  = 500;   // 2 Hz
inline constexpr uint32_t BEACON_JITTER_MS  = 40;    // random spread: anchors do not collide
inline constexpr uint32_t ANCHOR_LOST_MS    = 5000;  // central: anchor silent => lost (LED fault)
// ---- bracelet tracker
inline constexpr float    KALMAN_Q          = 1.0f;  // process noise (dB^2)
inline constexpr float    KALMAN_R          = 17.0f; // measurement noise (dB^2), indoor 10-20
inline constexpr uint32_t HEARD_TIMEOUT_MS  = 3000;  // anchor not heard for this long: ignored
inline constexpr float    HYSTERESIS_DB     = 4.0f;  // a new zone must be this much stronger
inline constexpr uint32_t TICK_MS           = 500;   // zone decision + history sample, 2 Hz
inline constexpr uint16_t HISTORY_LEN       = 48;    // 24 s at 2 Hz (> pre-impact look-back)
// Zone before the impact: majority vote over [detection - FROM, detection - TO].
// The 3.2 s window that triggered the detection holds the impact, so look
// further back than that.
inline constexpr uint32_t PRE_IMPACT_FROM_MS = 9000;
inline constexpr uint32_t PRE_IMPACT_TO_MS   = 4000;
inline constexpr uint32_t LOG_PERIOD_MS      = 5000; // "[ZONE] a30 -61 a31 -74 -> Casa" (calibration)
}  // namespace zone

// ---- compile-time checks
constexpr size_t cstr_len(const char* s) { return *s ? 1 + cstr_len(s + 1) : 0; }
constexpr bool zones_ok() {
    for (size_t i = 0; i < NUM_ZONES; ++i)
        if (ZONES[i].id == 0 || cstr_len(ZONES[i].name) > 12) return false;
    return true;
}
constexpr bool zone_exists(uint8_t z) {
    for (size_t i = 0; i < NUM_ZONES; ++i)
        if (ZONES[i].id == z) return true;
    return false;
}
constexpr bool anchors_ok() {
    for (size_t i = 0; i < NUM_ANCHORS; ++i)
        if (ANCHORS[i].id < 30 || ANCHORS[i].id > 39 || !zone_exists(ANCHORS[i].zone)) return false;
    return CENTRAL_ANCHOR_ZONE == 0 || zone_exists(CENTRAL_ANCHOR_ZONE);
}
static_assert(zones_ok(), "zone ids start at 1, names are at most 12 characters (LCD / ALARM.zone)");
static_assert(anchors_ok(), "anchor ids are 30..39 and every anchor points to an existing zone");
static_assert(zone::HISTORY_LEN * zone::TICK_MS > zone::PRE_IMPACT_FROM_MS,
              "the zone history must cover the pre-impact look-back");
static_assert(zone::PRE_IMPACT_FROM_MS > zone::PRE_IMPACT_TO_MS, "pre-impact interval");

}  // namespace cfg
