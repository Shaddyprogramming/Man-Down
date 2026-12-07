// =============================================================================
//  cfg_receiver.h  -  Receiver (NodeMCU ESP8266)
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  GPIO numbers, not NodeMCU Dx names (common/ must stay platform-neutral).
//  Avoid D3 (GPIO0), D4 (GPIO2) and D8 (GPIO15): boot strapping.
// =============================================================================
#pragma once

#include <stdint.h>

#include "../blink_pattern.h"

namespace cfg {
namespace rx {

// ------------------------------------------------------------------ pins
inline constexpr int PIN_I2C_SDA = 4;    // D2
inline constexpr int PIN_I2C_SCL = 5;    // D1
inline constexpr int PIN_BUZZER  = 2;    // D4. Buzzer + to 3V3, - to D4: D4 HIGH (silent) is what the ESP8266 needs to boot
// 3-pin buzzer modules with a transistor usually sound on LOW ("low level
// trigger"); a bare 2-pin active buzzer (D5 -> buzzer -> GND) sounds on HIGH.
// Buzzer silent when the LED blinks for an alarm -> flip this.
inline constexpr bool BUZZER_ACTIVE_LOW = true;    // sounds when D4 is pulled LOW
inline constexpr int PIN_LED     = 16;   // D0, active HIGH: the red LED is wired here
inline constexpr int PIN_BUTTON  = 0;    // D3 to GND, INPUT_PULLUP (do not hold it while powering on: that starts flash mode)

// ------------------------------------------------------------------ serial
inline constexpr uint32_t SERIAL_BAUD = 115200;
inline constexpr uint32_t STATS_PERIOD_MS = 30000;      // link counters on Serial

// ------------------------------------------------------------------ radio
inline constexpr uint8_t  RX_RING_SLOTS      = 8;       // frames buffered by the callback
inline constexpr uint8_t  RX_FRAMES_PER_LOOP = 4;       // handled per loop() pass

// ------------------------------------------------------------------ LCD 16x2 (PCF8574)
inline constexpr uint8_t  LCD_ADDR_PRIMARY   = 0x27;
inline constexpr uint8_t  LCD_ADDR_SECONDARY = 0x3F;   // probed if the primary is silent
inline constexpr uint8_t  LCD_COLS = 16;
inline constexpr uint8_t  LCD_ROWS = 2;
inline constexpr uint32_t LCD_I2C_HZ = 100000;          // PCF8574 is rated for 100 kHz
// One character costs ~1.3 ms on the PCF8574 at 100 kHz. Keep every loop()
// pass under 10 ms: at most this many LCD operations per pass.
inline constexpr uint8_t  LCD_MAX_OPS_PER_LOOP = 4;

// ------------------------------------------------------------------ OLED (tried first)
// 128x64 I2C OLED, same pins. 0.96" boards are usually SSD1306, 1.3" usually
// SH1106: with the wrong chip the picture is shifted / full of noise -> flip this.
inline constexpr bool     OLED_SH1106 = false;
inline constexpr uint8_t  OLED_ADDR_PRIMARY   = 0x3C;
inline constexpr uint8_t  OLED_ADDR_SECONDARY = 0x3D;
inline constexpr uint32_t OLED_I2C_HZ = 400000;          // one 128 B page ~3 ms: 1 page per loop pass

// ------------------------------------------------------------------ UI behaviour
inline constexpr uint32_t BUTTON_DEBOUNCE_MS  = 30;
inline constexpr uint32_t LONG_PRESS_MS       = 3000;  // ALARM_ACK action 2 (rezolvat)
inline constexpr uint32_t LAST_EVENT_SHOW_MS  = 5000;  // short press without alarm
inline constexpr uint8_t  MAX_ALARMS          = 4;     // events kept on the receiver
inline constexpr uint32_t SCREEN_ALTERNATE_MS = 2000;  // two messages share one screen
inline constexpr uint32_t LOOP_BUDGET_WARN_US = 10000; // log when a pass exceeds this

// ------------------------------------------------------------------ buzzer (active LOW)
inline constexpr BlinkStep BUZ_R2_STEPS[]        = {{200, 1800}};          // 200 ms every 2 s
inline constexpr BlinkStep BUZ_R3_STEPS[]        = {{500, 500}};
inline constexpr BlinkStep BUZ_ESCALATION_STEPS[] = {{100, 100}};
inline constexpr BlinkStep BUZ_LOST_STEPS[]      = {{80, 120}, {80, 29720}}; // 2 beeps now, then every 30 s

inline constexpr BlinkPattern BUZ_OFF        = constant_pattern(false);
inline constexpr BlinkPattern BUZ_R2         = make_pattern(BUZ_R2_STEPS, true);
inline constexpr BlinkPattern BUZ_R3         = make_pattern(BUZ_R3_STEPS, true);
inline constexpr BlinkPattern BUZ_ESCALATION = make_pattern(BUZ_ESCALATION_STEPS, true);
inline constexpr BlinkPattern BUZ_LOST       = make_pattern(BUZ_LOST_STEPS, true);

// ------------------------------------------------------------------ LED (one)
//   no bracelet connected      1 short blink every 5 s
//   bracelet connected, all OK 2 short blinks every 5 s
//   alarm / central lost       blink every 0.5 s
//   alarm confirmed            steady on
//   dark                       no power / crashed
inline constexpr BlinkStep LED_NOBODY_STEPS[]  = {{200, 4800}};
inline constexpr BlinkStep LED_OK_STEPS[]      = {{200, 400}, {200, 4200}};   // gap long enough to see 2
inline constexpr BlinkStep LED_PROBLEM_STEPS[] = {{150, 350}};

inline constexpr BlinkPattern LED_NOBODY  = make_pattern(LED_NOBODY_STEPS, true);
inline constexpr BlinkPattern LED_OK      = make_pattern(LED_OK_STEPS, true);
inline constexpr BlinkPattern LED_PROBLEM = make_pattern(LED_PROBLEM_STEPS, true);
inline constexpr BlinkPattern LED_ACKED   = constant_pattern(true);

}  // namespace rx
}  // namespace cfg
