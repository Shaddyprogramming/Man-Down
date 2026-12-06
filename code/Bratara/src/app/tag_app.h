// =============================================================================
//  tag_app.h  -  Bracelet-wide shared state and inter-task queues
// -----------------------------------------------------------------------------
//  Shared values are single-writer atomics (plain loads/stores, safe on the
//  single-core RISC-V C3 without the A extension).
//    writer imu_task   : activity_mg, imu_ok
//    writer sense_task : fsm_state
//    writer adc task   : worn, bpm, pulse_dc_mv, pulse_ac_mv
//    writer scream task: mic_level_e4
//    writer sense_task : buzzer_on_ms
//    writer comm_task  : central_online
//    writer setup()    : stream_mode, model_ok
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <atomic>
#include <stdint.h>

#include "protocol.h"
#include "tag_events.h"

#ifndef TAG_ID
#define TAG_ID 1
#endif

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

namespace tag {

constexpr uint8_t SELF_ID = TAG_ID;

struct Shared {
    std::atomic<uint8_t>  fsm_state{proto::TAG_IDLE};
    std::atomic<uint8_t>  worn{0};
    std::atomic<uint8_t>  bpm{0};
    std::atomic<uint16_t> activity_mg{0};
    std::atomic<uint16_t> pulse_dc_mv{0};    // for the [STATUS] line (calibration)
    std::atomic<uint16_t> pulse_ac_mv{0};
    std::atomic<uint16_t> mic_level_e4{0};   // RMS of the last mic window x 10000 (full scale = 10000)
    std::atomic<uint32_t> buzzer_on_ms{0};   // last millis() the buzzer was sounding (sense task)
    std::atomic<bool>     central_online{false};
    std::atomic<bool>     stream_mode{false};
    std::atomic<bool>     imu_ok{false};
    std::atomic<bool>     model_ok{false};
};

extern Shared g_shared;

// Task handles (infer is notified by imu_task every INFER_STRIDE samples).
extern TaskHandle_t g_task_imu;
extern TaskHandle_t g_task_infer;
extern TaskHandle_t g_task_comm;
extern TaskHandle_t g_task_sense;
extern TaskHandle_t g_task_adc;
extern TaskHandle_t g_task_scream;

bool queues_init();
QueueHandle_t fsm_queue();
QueueHandle_t tx_queue();
QueueHandle_t rx_queue();

// Non-blocking posts (return false if the queue is full; caller logs).
bool post_fsm(const FsmEvent& e);
bool post_tx(uint8_t type, const void* payload, uint8_t len, bool qos1, uint16_t key,
             bool supersede = false);

}  // namespace tag
