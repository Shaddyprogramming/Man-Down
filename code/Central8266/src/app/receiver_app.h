// =============================================================================
//  receiver_app.h  -  The supervisor's interface: glue between link, store, UI
// -----------------------------------------------------------------------------
//  Supervisor button (D7):
//    short press during an alarm  -> ALARM_ACK action 1 ("vin"), buzzer off
//    long press (3 s)             -> ALARM_ACK action 2 ("rezolvat"); the alarm
//                                    leaves the screen only when the central
//                                    publishes STATE R0
//    short press without alarm    -> last event for 5 s
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "button_logic.h"
#include "protocol.h"
#include "ui/text_view.h"

namespace app {

void begin(TextView* view, uint32_t now);   // view may be nullptr (no screen found)

// Callbacks from central_link
void on_message(const proto::MsgHeader& h, const uint8_t* payload, size_t len, uint32_t now);
void on_link(bool central_online, uint32_t now);

void on_button(ButtonLogic::Event ev, uint32_t now);

// Recompute screen + alert mode (cheap), drive outputs.
void update(uint32_t now);

}  // namespace app
