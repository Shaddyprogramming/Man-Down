// =============================================================================
//  comm_task.h  -  The only task that touches the radio and the QoS engine
// -----------------------------------------------------------------------------
//  Every COMM_TICK_MS:
//    * drain the RX queue (filled by the ESP-NOW callback): ACKs, NOTIFY,
//      central heartbeats -> state machine events
//    * drain the TX queue (requests from the state machine)
//    * QoS 1 retransmissions
//    * heartbeat to the central every second
//    * Last Will on the central (5 s silence -> CENTRAL_LINK offline)
//    * zone anchors: BEACON RSSI -> zone tracker (2 Hz decision)
//    * STREAM mode: forward raw samples
// =============================================================================
#pragma once

namespace comm {

bool init();          // radio + QoS + peer; call before starting the task
void task(void* arg);

}  // namespace comm
