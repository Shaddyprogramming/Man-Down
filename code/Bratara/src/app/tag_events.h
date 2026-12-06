// =============================================================================
//  tag_events.h  -  Messages exchanged between the bracelet tasks
// -----------------------------------------------------------------------------
//    infer_task --FsmEvent--> sense_task (state machine)
//    comm_task  --FsmEvent--> sense_task (ACK, NOTIFY, central link)
//    sense_task --TxRequest-> comm_task  (FALL, CANCEL, SOS, IMU window)
//  Only comm_task touches the radio and the QoS engine.
// =============================================================================
#pragma once

#include <stdint.h>

#include "protocol.h"

namespace tag {

enum class FsmEventType : uint8_t {
    FALL_DETECTED,   // infer: p >= threshold twice in a row
    CENTRAL_ACKED,   // comm: QoS ACK for FALL / SOS (value = acked type)
    NOTIFY,          // comm: NOTIFY from central (value = status)
    CENTRAL_LINK,    // comm: central online (value 1) / lost (value 0)
    SCREAM_DETECTED, // scream_task: 2 windows >= threshold (p_fall = p_scream 0..255)
};

struct FsmEvent {
    FsmEventType type;
    uint8_t      value;
    uint8_t      hdr_flags;   // NOTIFY: FLAG_RETAINED
    uint8_t      p_fall;      // FALL_DETECTED: 0..255
    uint16_t     event_id;
    uint16_t     peak_mg;     // FALL_DETECTED
};

// Special TxRequest types handled by comm_task itself:
//   TX_IMU_WINDOW   send the stored detection window as IMU_FRAG frames
//   TX_CANCEL_EVENT drop the QoS retries still pending for event 'key'
constexpr uint8_t TX_IMU_WINDOW   = proto::MSG_IMU_FRAG;
constexpr uint8_t TX_CANCEL_EVENT = 0xFE;

struct TxRequest {
    uint8_t  type;            // proto::MsgType (or TX_IMU_WINDOW)
    uint8_t  len;
    bool     qos1;
    bool     supersede;
    uint16_t key;             // event id
    uint8_t  payload[proto::MAX_PAYLOAD];
};

}  // namespace tag
