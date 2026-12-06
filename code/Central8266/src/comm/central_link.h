// =============================================================================
//  central_link.h  -  Receiver <-> central: QoS 1, heartbeat, HELLO, Last Will
// -----------------------------------------------------------------------------
//    * HELLO at boot (and when the central comes back): the central answers
//      with the retained STATE and the open ALARM, so a reset during an alarm
//      does not lose it (T10)
//    * HB_RX every second
//    * central silent for 5 s -> "CENTRAL OFFLINE" (T9)
//    * new frames are handed to the application through a callback
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

namespace central_link {

using DeliverFn = void (*)(const proto::MsgHeader& h, const uint8_t* payload, size_t len, uint32_t now);
using LinkFn    = void (*)(bool central_online, uint32_t now);

bool begin(DeliverFn on_message, LinkFn on_link);
void poll(uint32_t now);   // bounded work, call every loop()

bool send(uint8_t type, const void* payload, size_t len, bool qos1, uint16_t key, uint32_t now);

bool central_online();
bool central_ever_seen();

void print_stats();

}  // namespace central_link
