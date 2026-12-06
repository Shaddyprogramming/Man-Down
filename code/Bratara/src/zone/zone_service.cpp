// =============================================================================
//  zone_service.cpp
// =============================================================================
#include "zone_service.h"

#include <freertos/FreeRTOS.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "log.h"
#include "node_directory.h"
#include "zone_tracker.h"

namespace zone_service {

namespace cz = cfg::zone;
static const char* MOD = "ZONE";

static zone::ZoneTracker s_tracker;
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t          s_last_tick = 0;
static uint32_t          s_last_log = 0;
static uint8_t           s_logged_zone = proto::ZONE_UNKNOWN;

void begin() {
    portENTER_CRITICAL(&s_mux);
    s_tracker.begin();
    portEXIT_CRITICAL(&s_mux);
    LOGI(MOD, "%u anchor(s), %u zone(s), hysteresis %.1f dB", s_tracker.anchor_count(),
         (unsigned)cfg::NUM_ZONES, (double)cz::HYSTERESIS_DB);
}

void on_rssi(uint8_t node_id, int8_t rssi, uint32_t now) {
    portENTER_CRITICAL(&s_mux);
    s_tracker.on_rssi(node_id, rssi, now);
    portEXIT_CRITICAL(&s_mux);
}

static void log_state(uint32_t now, uint8_t z) {
    // "[ZONE] A30 -61  A31 -74  A32 --  -> Casa" : the calibration walk
    char buf[160];
    int n = 0;
    for (uint8_t i = 0; i < s_tracker.anchor_count() && n < (int)sizeof(buf) - 24; ++i) {
        char label[8];
        nodes::label(s_tracker.anchor_node(i), label, sizeof(label));
        if (s_tracker.anchor_heard(i, now))
            n += snprintf(buf + n, sizeof(buf) - n, "%s %.0f  ", label, (double)s_tracker.anchor_score(i));
        else
            n += snprintf(buf + n, sizeof(buf) - n, "%s --  ", label);
    }
    const char* name = nodes::zone_name(z);
    LOGI(MOD, "%s-> %s", buf, name ? name : "?");
}

void tick(uint32_t now) {
    if ((uint32_t)(now - s_last_tick) < cz::TICK_MS) return;
    s_last_tick = now;
    portENTER_CRITICAL(&s_mux);
    s_tracker.tick(now);
    const uint8_t z = s_tracker.current();
    portEXIT_CRITICAL(&s_mux);

    // Logging outside the critical section (reads are benign races).
    if (z != s_logged_zone || (uint32_t)(now - s_last_log) >= cz::LOG_PERIOD_MS) {
        s_logged_zone = z;
        s_last_log = now;
        log_state(now, z);
    }
}

uint8_t current() {
    portENTER_CRITICAL(&s_mux);
    const uint8_t z = s_tracker.current();
    portEXIT_CRITICAL(&s_mux);
    return z;
}

uint8_t before_impact(uint32_t t_detect) {
    portENTER_CRITICAL(&s_mux);
    const uint8_t z = s_tracker.before_impact(t_detect);
    portEXIT_CRITICAL(&s_mux);
    return z;
}

}  // namespace zone_service
