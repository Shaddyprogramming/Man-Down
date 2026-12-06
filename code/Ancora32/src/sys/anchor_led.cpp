// =============================================================================
//  anchor_led.cpp
// =============================================================================
#include "anchor_led.h"

#include <Arduino.h>

#include "config.h"

namespace anchor_led {

namespace ca = cfg::anchor;
static BlinkPlayer s_player;
static bool    s_level = false;
static uint8_t s_count = 0;

static void write(bool on) {
    if (ca::PIN_LED < 0) return;
    digitalWrite(ca::PIN_LED, (on != ca::LED_ACTIVE_LOW) ? HIGH : LOW);
}

void begin() {
    if (ca::PIN_LED < 0) return;
    pinMode(ca::PIN_LED, OUTPUT);
    write(false);
}

void beacon(uint32_t now) {
    if (++s_count < ca::LED_EVERY_N) return;
    s_count = 0;
    s_player.play(ca::LED_BEACON, now, true);
}

void error(uint32_t now) { s_player.play(ca::LED_ERROR, now); }

void update(uint32_t now) {
    const bool on = s_player.update(now);
    if (on != s_level) {
        s_level = on;
        write(on);
    }
}

}  // namespace anchor_led
