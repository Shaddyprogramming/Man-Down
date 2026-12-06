// =============================================================================
//  imu_task.cpp
// =============================================================================
#include "imu_task.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "activity.h"
#include "app/tag_app.h"
#include "config.h"
#include "log.h"
#include "mpu6500.h"
#include "sample_ring.h"

namespace imu {

namespace ct = cfg::tag;
static const char* MOD = "IMU";

static Mpu6500           s_mpu;
static TwoWire*          s_wire = nullptr;
static SemaphoreHandle_t s_drdy = nullptr;
static ActivityMeter     s_activity;

static volatile uint32_t s_samples  = 0;
static volatile uint32_t s_timeouts = 0;
static volatile uint32_t s_errors   = 0;
static volatile uint32_t s_fresh    = 0;   // pushed since the last (re)start
static volatile uint16_t s_settle   = 0;   // readings still to drop after a (re)start

static void IRAM_ATTR on_data_ready() {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_drdy, &woken);
    if (woken) portYIELD_FROM_ISR();
}

bool init(TwoWire& wire) {
    s_wire = &wire;
    if (!s_drdy) s_drdy = xSemaphoreCreateBinary();
    pinMode(ct::PIN_IMU_INT, INPUT);
    const bool ok = s_mpu.begin(wire, ct::IMU_ADDR);
    tag::g_shared.imu_ok.store(ok);
    s_settle = ct::IMU_SETTLE_SAMPLES;
    s_fresh = 0;
    attachInterrupt(digitalPinToInterrupt(ct::PIN_IMU_INT), on_data_ready, RISING);
    return ok;
}

uint32_t samples_read() { return s_samples; }
uint32_t int_timeouts() { return s_timeouts; }
uint32_t read_errors()  { return s_errors; }
uint32_t fresh_samples() { return s_fresh; }

void task(void*) {
    uint16_t since_infer = 0;
    uint32_t last_reinit = 0;

    for (;;) {
        if (xSemaphoreTake(s_drdy, pdMS_TO_TICKS(ct::IMU_INT_TIMEOUT_MS)) != pdTRUE) {
            // No data-ready: sensor lost, unplugged or reset (brown-out).
            s_timeouts = s_timeouts + 1;
            tag::g_shared.imu_ok.store(false);
            const uint32_t now = millis();
            if (now - last_reinit >= ct::IMU_REINIT_BACKOFF_MS) {
                last_reinit = now;
                LOGW(MOD, "no data-ready for %lu ms, re-initialising",
                     (unsigned long)ct::IMU_INT_TIMEOUT_MS);
                const bool ok = s_mpu.begin(*s_wire, ct::IMU_ADDR);
                tag::g_shared.imu_ok.store(ok);
                s_settle = ct::IMU_SETTLE_SAMPLES;   // the old samples and the new ones must not share a window
                s_fresh = 0;
            }
            continue;
        }

        ImuSample s;
        if (!s_mpu.read(s.raw)) {
            s_errors = s_errors + 1;
            continue;
        }
        if (s_settle) {   // start-up readings: drop them
            s_settle = s_settle - 1;
            continue;
        }
        s.t_ms = millis();
        g_imu_ring.push(s);
        s_samples = s_samples + 1;
        s_fresh = s_fresh + 1;
        tag::g_shared.imu_ok.store(true);

        s_activity.add(s.raw);
        tag::g_shared.activity_mg.store(s_activity.activity_mg());

        if (++since_infer >= ct::INFER_STRIDE) {
            since_infer = 0;
            if (tag::g_task_infer) xTaskNotifyGive(tag::g_task_infer);
        }
    }
}

}  // namespace imu
