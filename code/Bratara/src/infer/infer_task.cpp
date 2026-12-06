// =============================================================================
//  infer_task.cpp
// =============================================================================
#include "infer_task.h"

#include <Arduino.h>
#include <esp_heap_caps.h>

#include "app/tag_app.h"
#include "config.h"
#include "decision.h"
#include "detection_store.h"
#include "imu/imu_task.h"
#include "imu/sample_ring.h"
#include "log.h"
#include "model/model.h"
#include "model/preprocess.h"

namespace infer {

namespace ct = cfg::tag;
static const char* MOD = "INFER";

// Large buffers are static (task stack stays small).
static ImuSample     s_raw[ct::WINDOW_SAMPLES];
static model::Window s_win;
static int16_t       s_raw_only[ct::WINDOW_SAMPLES][6];
static FallDecision  s_decision;

bool init() {
    detection::init();
    const bool ok = model::init();
    tag::g_shared.model_ok.store(ok);
    LOGI(MOD, "backend %s %s, arena %u B", model::backend_name(), ok ? "ready" : "FAILED",
         (unsigned)model::arena_used_bytes());
    return ok;
}

void task(void*) {
    uint32_t n_infer = 0, max_us = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (tag::g_shared.stream_mode.load() || !tag::g_shared.model_ok.load()) continue;
        if (imu::fresh_samples() < ct::WINDOW_SAMPLES) continue;   // window must not hold start-up readings
        if (!g_imu_ring.copy_last(s_raw, ct::WINDOW_SAMPLES)) continue;

        for (uint16_t i = 0; i < ct::WINDOW_SAMPLES; ++i) prep::raw_to_physical(s_raw[i].raw, s_win[i]);

        const uint32_t t0 = micros();
        const model::Output out = model::run(s_win);
        const uint32_t total_us = micros() - t0;
        if (!out.ok) continue;

        n_infer++;
        if (out.infer_us > max_us) max_us = out.infer_us;
        LOGD(MOD, "p=%.3f infer=%lu us total=%lu us", (double)out.p_fall,
             (unsigned long)out.infer_us, (unsigned long)total_us);
        if (n_infer % ct::INFER_STATS_EVERY == 0) {
            LOGI(MOD, "p=%.3f infer=%lu us (max %lu) heap free %u B, min %u B", (double)out.p_fall,
                 (unsigned long)out.infer_us, (unsigned long)max_us,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT));
        }
        if (total_us > ct::INFER_BUDGET_US) {
            LOGE(MOD, "inference %lu us exceeds the stride budget", (unsigned long)total_us);
        } else if (out.infer_us > ct::INFER_TARGET_US) {
            LOGW(MOD, "inference %lu us above the %lu ms target", (unsigned long)out.infer_us,
                 (unsigned long)(ct::INFER_TARGET_US / 1000));
        }

        const uint32_t now = millis();
        const bool armed = tag::g_shared.fsm_state.load() == proto::TAG_IDLE;
        if (!s_decision.update(out.p_fall, now, armed)) continue;

        // ---- fall detected
        for (uint16_t i = 0; i < ct::WINDOW_SAMPLES; ++i)
            for (uint8_t a = 0; a < 6; ++a) s_raw_only[i][a] = s_raw[i].raw[a];
        detection::store(s_raw, ct::WINDOW_SAMPLES);

        tag::FsmEvent e{};
        e.type    = tag::FsmEventType::FALL_DETECTED;
        e.p_fall  = (uint8_t)(out.p_fall * 255.0f + 0.5f);
        e.peak_mg = prep::peak_mg(s_raw_only, ct::WINDOW_SAMPLES);
        if (!tag::post_fsm(e)) LOGE(MOD, "FSM queue full, detection lost");
        LOGI(MOD, "FALL detected p=%.2f peak=%u mg", (double)out.p_fall, e.peak_mg);
    }
}

}  // namespace infer
