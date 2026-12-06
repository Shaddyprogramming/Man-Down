// =============================================================================
//  cfg_anchor.h  -  Zone anchor firmware (ESP32-C3 SuperMini, ESP32, ESP8266)
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  The anchor only broadcasts BEACON frames (timing in cfg_zones.h).
//  It finds its own node id and zone by looking up its MAC in cfg::ANCHORS,
//  so the same firmware goes on every anchor. Not listed => no beacons,
//  fast LED blink and a ready-to-paste config line on Serial.
//  LED pin / polarity come from the PlatformIO environment (board specific).
// =============================================================================
#pragma once

#include <stdint.h>

#include "../blink_pattern.h"

// Board-specific, set by ancora/platformio.ini. -1 = no LED.
#ifndef ANCHOR_LED_PIN
#define ANCHOR_LED_PIN 8            // ESP32-C3 SuperMini blue LED
#endif
#ifndef ANCHOR_LED_ACTIVE_LOW
#define ANCHOR_LED_ACTIVE_LOW 1
#endif

namespace cfg {
namespace anchor {

inline constexpr uint32_t SERIAL_BAUD = 115200;
inline constexpr int      PIN_LED        = ANCHOR_LED_PIN;
inline constexpr bool     LED_ACTIVE_LOW = ANCHOR_LED_ACTIVE_LOW != 0;

// Radio output power, the SAME on every anchor so RSSI compares fairly.
// 8.5 dBm still covers a small store and makes zone borders sharper; it also
// avoids the brown-outs / bad Wi-Fi of some ESP32-C3 SuperMini batches at
// full power. Units: 0.25 dBm (ESP32 esp_wifi_set_max_tx_power).
inline constexpr int8_t   TX_POWER_QDBM = 34;   // 8.5 dBm

// ---- LED: short blink on every 4th beacon = alive
inline constexpr uint8_t  LED_EVERY_N = 4;
inline constexpr BlinkStep LED_BEACON_STEPS[]  = {{20, 0}};
inline constexpr BlinkPattern LED_BEACON = make_pattern(LED_BEACON_STEPS, false);
// MAC not in cfg::ANCHORS / radio failure: fast blink forever
inline constexpr BlinkStep LED_ERROR_STEPS[] = {{100, 100}};
inline constexpr BlinkPattern LED_ERROR = make_pattern(LED_ERROR_STEPS, true);

inline constexpr uint32_t STATS_PERIOD_MS     = 30000;
inline constexpr uint32_t NOT_LISTED_LOG_MS   = 5000;   // repeat the paste line

}  // namespace anchor
}  // namespace cfg
