// =============================================================================
//  tag_fsm.h  -  Bracelet state machine (runs inside sense_task)
// -----------------------------------------------------------------------------
//  State          Entered when                    LED (GPIO10)            Buzzer (GPIO20)
//  IDLE           boot, cancel, alarm resolved    1 short pulse / 3 s     silent
//                                                 (2 pulses / 2 s if central lost)
//  CANCEL_WINDOW  fall detected                   4 Hz, 10 s              long beep, then 2 Hz beeps
//  ALERT_SENT     FALL or SOS sent                1 Hz, waiting for ACK   1 Hz beeps
//  ALERT_ACKED    ACK from central                solid on                2 quick beeps, then a
//                                                 NOTIFY 2: 3 long pulses   locator chirp every 5 s
//                                                 NOTIFY 3: back to IDLE  NOTIFY 2: 3 long beeps
//                                                                         NOTIFY 3: one beep
//  STREAM         button held at power-on         2 fast pulses / 1 s     silent
//
//  Button:  IDLE long press (3 s) -> SOS, straight to ALERT_SENT.
//           CANCEL_WINDOW short press -> CANCEL + 2 confirm pulses -> IDLE.
//           CANCEL_WINDOW long press -> SOS (worker is conscious and asks
//             for help; decision not in the brief, see README).
//           ALERT_* : ignored (only the supervisor closes an alarm).
//  Scream:  IDLE -> SCREAM at once, its own event, R1 info at the central;
//           the bracelet stays silent and IDLE.
//           a scream up to SCREAM_WITH_FALL_MS before a fall, or during its
//           cancel window -> SCREAM follows the FALL (same event): R3.
//           ALERT_* -> SCREAM for the open event (the central raises it to R3).
//
//  Pure logic: all side effects go through FsmIo, so it can be unit tested.
// =============================================================================
#pragma once

#include <stdint.h>

#include "blink_pattern.h"
#include "button_logic.h"
#include "protocol.h"

namespace tag {

struct FsmIo {
    void     (*set_led)(const BlinkPattern& base);       // steady pattern of the state
    void     (*flash_led)(const BlinkPattern& oneshot);  // overlay, then back to base
    void     (*set_buzzer)(const BlinkPattern& base);    // steady buzzer pattern of the state
    void     (*buzz)(const BlinkPattern& oneshot);       // one-shot sound cue
    bool     (*send)(uint8_t type, const void* payload, uint8_t len, bool qos1, uint16_t key);
    void     (*send_imu_window)(uint16_t event_id);      // 3 x IMU_FRAG of the trigger window
    void     (*cancel_pending)(uint16_t event_id);       // drop QoS retries of a closed event
    uint16_t (*new_event_id)();                          // persistent counter, never 0
    uint8_t  (*worn)();
    uint8_t  (*zone_now)();                              // current store zone (0 = unknown)
    uint8_t  (*zone_before_impact)(uint32_t t_detect);   // zone a few seconds before a fall
};

class TagFsm {
public:
    void begin(const FsmIo& io, bool stream_mode, uint32_t now);

    void on_fall_detected(uint8_t p_fall, uint16_t peak_mg, uint32_t now);
    void on_scream_detected(uint8_t p_scream, uint32_t now);
    void on_button(ButtonLogic::Event ev, uint32_t now);
    void on_central_acked(uint8_t acked_type, uint16_t event_id, uint32_t now);
    void on_notify(uint16_t event_id, uint8_t status, bool retained, uint32_t now);
    void on_central_link(bool online, uint32_t now);
    void tick(uint32_t now);

    proto::TagState state() const { return state_; }
    uint16_t        event_id() const { return event_id_; }
    static const char* state_name(proto::TagState s);

private:
    void enter(proto::TagState s, uint32_t now);
    void refresh_outputs();
    void send_sos(uint32_t now);
    void send_scream();

    FsmIo           io_{};
    proto::TagState state_ = proto::TAG_IDLE;
    bool            central_online_ = false;
    bool            supervisor_coming_ = false;
    uint16_t        event_id_ = 0;
    uint8_t         p_fall_ = 0;
    uint16_t        peak_mg_ = 0;
    uint8_t         zone_ = proto::ZONE_UNKNOWN;   // frozen at detection (FALL) / press (SOS)
    bool            scream_also_ = false;    // scream before / during this fall: send SCREAM after it
    uint8_t         p_scream_ = 0;
    bool            have_scream_ = false;    // a scream was heard ...
    uint32_t        t_scream_ = 0;           // ... at this time
    uint32_t        t_detect_ = 0;
    uint32_t        t_state_ = 0;
};

}  // namespace tag
