// =============================================================================
//  scream_task.cpp  -  see scream_task.h
// =============================================================================
#include "scream_task.h"

#include <Arduino.h>

#include "adc_stream.h"
#include "app/tag_app.h"
#include "config.h"
#include "log.h"
#include "model/scream_net_q.h"

namespace scream_task {

namespace ct = cfg::tag;
static const char* MOD = "SCREAM";
static QueueHandle_t s_windows = nullptr;

QueueHandle_t init() {
    if (!ct::SCREAM_ENABLED) return nullptr;
    if (!screamnet::init()) {
        LOGE(MOD, "scream network does not fit the fixed-point engine: detection off");
        return nullptr;
    }
    s_windows = xQueueCreate(1, sizeof(scream::Window));
    LOGI(MOD, "scream network ready, %u B RAM", (unsigned)screamnet::ram_bytes());
    return s_windows;
}

void task(void*) {
    scream::Decision decision;
    scream::Window w;
    for (;;) {
        if (xQueueReceive(s_windows, &w, portMAX_DELAY) != pdTRUE) continue;
        const uint32_t t0 = millis();
        if (w.own_noise) {   // our own beeps, not a person: not analysed, breaks a run of hits
            decision.update(w, 0.0f);
            continue;
        }
        float level = 0.0f;
        const float p = screamnet::predict(adc_stream::front(), w, &level);
        tag::g_shared.mic_level_e4.store((uint16_t)(level * 10000.0f > 65535.0f ? 65535 : level * 10000.0f));
        if (p < 0.0f) {
            LOGW(MOD, "window %u overwritten before it was read (CPU busy)", (unsigned)w.index);
            decision.reset();
            continue;
        }
        if (ct::SCREAM_LOG_WINDOWS && p > 0.0f)
            LOGI(MOD, "window %u p=%.3f level=%.4f (%lu ms)", (unsigned)w.index, (double)p, (double)level,
                 (unsigned long)(millis() - t0));
        // Only an idle or alarming bracelet reacts; STREAM mode records data.
        if (!decision.update(w, p) || tag::g_shared.stream_mode.load()) continue;
        LOGW(MOD, "SCREAM detected (p=%.3f)", (double)p);
        tag::FsmEvent e{};
        e.type = tag::FsmEventType::SCREAM_DETECTED;
        e.p_fall = (uint8_t)(p * 255.0f + 0.5f);
        if (!tag::post_fsm(e)) LOGE(MOD, "FSM queue full (SCREAM)");
    }
}

}  // namespace scream_task
