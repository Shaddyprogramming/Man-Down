// =============================================================================
//  Man-down demo - BRACELET (ESP32-C3 SuperMini)
// -----------------------------------------------------------------------------
//  Detects falls on the edge, opens the 10 s cancel window, sends events,
//  heartbeats and the trigger IMU window to the central over ESP-NOW.
//
//  Tasks (single core, 160 MHz):
//    imu_task    high    25 Hz data-ready -> ring buffer, activity_mg
//    infer_task  medium  every 0.2 s: 3.2 s window -> fall network -> decision rule
//    comm_task   medium  radio, QoS 1, heartbeat, Last Will, STREAM
//    adc_task    above   continuous ADC (DMA): microphone 16 kHz -> scream
//                medium  spectrogram, pulse 100 Hz -> worn / bpm
//    sense_task  low     button, LED, buzzer, state machine
//    scream_task lowest  scream network on each loud 1 s window (every 0.5 s)
//
//  Module map (src/):
//    app/    shared state, queues, inter-task messages
//    imu/    MPU-6500 driver, ring buffer, activity, imu_task
//    model/  model interface + backends (native fall net = fixed-point port),
//            preprocessing, contract, equivalence / self-test
//  networks/ the trained networks exactly as exported by the notebooks
//    infer/  decision rule, detection snapshot, infer_task
//    fsm/    bracelet state machine
//    comm/   ESP-NOW radio, comm_task, STREAM sender
//    sense/  pulse processing, LED and buzzer drivers, sense_task
//    audio/  continuous ADC (mic + pulse), streaming spectrogram, scream_task
//            (the scream network itself: model/scream_net_q)
//    sys/    persistent event id
//  Shared with the other boards: ../common (protocol, config, QoS, log...)
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <esp_mac.h>

#include "app/tag_app.h"
#include "audio/adc_stream.h"
#include "audio/scream_task.h"
#include "comm/comm_task.h"
#include "config.h"
#include "identity.h"
#include "imu/imu_task.h"
#include "infer/infer_task.h"
#include "log.h"
#include "model/equivalence_test.h"
#include "model/model.h"
#include "node_directory.h"
#include "sense/buzzer.h"
#include "sense/sense_task.h"
#include "sys/event_counter.h"

namespace ct = cfg::tag;
static const char* MOD = "BOOT";

static void start_task(TaskFunction_t fn, const char* name, uint32_t stack, uint32_t prio,
                       TaskHandle_t* handle) {
    if (xTaskCreate(fn, name, stack, nullptr, prio, handle) != pdPASS) {
        LOGE(MOD, "cannot create task %s", name);
    }
}

void setup() {
    // Buzzer silent before anything else (GPIO20 floats / is UART0 RX at reset).
    Buzzer::silence_early(ct::PIN_BUZZER);
    // Selecting STREAM mode needs the button state before anything else.
    const bool stream_mode = sense::boot_hold_selects_stream();

    Serial.begin(ct::SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    Serial.setTxTimeoutMs(0);   // never block when no USB host is listening
#endif

#if MODEL_BACKEND == MODEL_BACKEND_STUB
    const char* backend = "STUB (heuristic, not the trained model)";
#elif MODEL_BACKEND == MODEL_BACKEND_NATIVE
    const char* backend = "trained fall network (fixed-point)";
#elif MODEL_BACKEND == MODEL_BACKEND_TFLM
    const char* backend = "TFLite Micro";
#else
    const char* backend = "Edge Impulse";
#endif
    const cfg::TagInfo* me = nodes::tag_info(tag::SELF_ID);
    LOGI(MOD, "man-down BRACELET TAG%u fw %s (%s, %s), model backend: %s", tag::SELF_ID, FW_VERSION,
         me ? me->name : "?", me ? me->zone : "?", backend);
    if (!me) LOGE(MOD, "TAG_ID %u is not in cfg::TAGS (cfg_roster.h)", tag::SELF_ID);
    if (stream_mode) LOGI(MOD, "button held at power-on: STREAM (data collection) mode");

    tag::g_shared.stream_mode.store(stream_mode);
    event_counter::begin();
    if (!tag::queues_init()) LOGE(MOD, "queue allocation failed");

    Wire.begin(ct::PIN_I2C_SDA, ct::PIN_I2C_SCL, ct::I2C_HZ);
    if (!imu::init(Wire)) LOGE(MOD, "IMU init failed, imu_task will keep retrying");

    infer::init();
#if defined(RUN_EQUIVALENCE_TEST)
    equivalence::run();
#endif

    if (!comm::init()) LOGE(MOD, "radio init failed");
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (me) identity::check("TAG", me->mac, mac);

    sense::init(stream_mode);
    const QueueHandle_t scream_windows = scream_task::init();
    if (!adc_stream::init(scream_windows)) LOGE(MOD, "ADC stream failed: no pulse sensor, no scream detection");

    start_task(sense::task, "sense", ct::STACK_SENSE, ct::PRIO_SENSE, &tag::g_task_sense);
    start_task(comm::task, "comm", ct::STACK_COMM, ct::PRIO_COMM, &tag::g_task_comm);
    start_task(infer::task, "infer", ct::STACK_INFER, ct::PRIO_INFER, &tag::g_task_infer);
    start_task(imu::task, "imu", ct::STACK_IMU, ct::PRIO_IMU, &tag::g_task_imu);
    start_task(adc_stream::task, "adc", ct::STACK_ADC, ct::PRIO_ADC, &tag::g_task_adc);
    if (scream_windows) start_task(scream_task::task, "scream", ct::STACK_SCREAM, ct::PRIO_SCREAM, &tag::g_task_scream);
    LOGI(MOD, "tasks started, free heap %u B", (unsigned)ESP.getFreeHeap());
}

void loop() {
    // Everything runs in FreeRTOS tasks; the Arduino loop task is not needed.
    vTaskDelete(nullptr);
}
