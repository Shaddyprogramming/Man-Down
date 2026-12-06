// =============================================================================
//  tag_app.cpp  -  Shared state + queues
// =============================================================================
#include "tag_app.h"

#include <string.h>

#include "comm/radio.h"
#include "config.h"

namespace tag {

Shared g_shared;

TaskHandle_t g_task_imu   = nullptr;
TaskHandle_t g_task_infer = nullptr;
TaskHandle_t g_task_comm  = nullptr;
TaskHandle_t g_task_sense = nullptr;
TaskHandle_t g_task_adc = nullptr;
TaskHandle_t g_task_scream = nullptr;

static QueueHandle_t s_fsm_q = nullptr;
static QueueHandle_t s_tx_q  = nullptr;
static QueueHandle_t s_rx_q  = nullptr;

bool queues_init() {
    s_fsm_q = xQueueCreate(cfg::tag::FSM_QUEUE_LEN, sizeof(FsmEvent));
    s_tx_q  = xQueueCreate(cfg::tag::TX_QUEUE_LEN, sizeof(TxRequest));
    s_rx_q  = xQueueCreate(cfg::tag::RX_QUEUE_LEN, sizeof(radio::RxFrame));
    return s_fsm_q && s_tx_q && s_rx_q;
}

QueueHandle_t fsm_queue() { return s_fsm_q; }
QueueHandle_t tx_queue()  { return s_tx_q; }
QueueHandle_t rx_queue()  { return s_rx_q; }

bool post_fsm(const FsmEvent& e) {
    return xQueueSend(s_fsm_q, &e, 0) == pdTRUE;
}

bool post_tx(uint8_t type, const void* payload, uint8_t len, bool qos1, uint16_t key,
             bool supersede) {
    static TxRequest r;   // only sense_task posts TX requests: no reentrancy
    if (len > sizeof(r.payload)) return false;
    r.type = type;
    r.len = len;
    r.qos1 = qos1;
    r.supersede = supersede;
    r.key = key;
    if (len && payload) memcpy(r.payload, payload, len);
    return xQueueSend(s_tx_q, &r, 0) == pdTRUE;
}

}  // namespace tag
