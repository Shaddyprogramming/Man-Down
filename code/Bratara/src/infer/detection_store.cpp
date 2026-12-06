// =============================================================================
//  detection_store.cpp
// =============================================================================
#include "detection_store.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>

namespace detection {

static SemaphoreHandle_t s_mutex = nullptr;
static Snapshot s_snap;
static bool s_valid = false;

void init() {
    if (!s_mutex) s_mutex = xSemaphoreCreateMutex();
}

void store(const ImuSample* window, uint16_t n) {
    if (n > cfg::tag::WINDOW_SAMPLES) n = cfg::tag::WINDOW_SAMPLES;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_snap.event_id = 0;
    s_snap.n = n;
    for (uint16_t i = 0; i < n; ++i) memcpy(s_snap.raw[i], window[i].raw, sizeof(s_snap.raw[i]));
    s_valid = true;
    xSemaphoreGive(s_mutex);
}

void set_event_id(uint16_t event_id) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_snap.event_id = event_id;
    xSemaphoreGive(s_mutex);
}

bool copy(Snapshot& out) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const bool v = s_valid;
    if (v) out = s_snap;
    xSemaphoreGive(s_mutex);
    return v;
}

}  // namespace detection
