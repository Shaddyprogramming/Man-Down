// =============================================================================
//  anchor_led.h  -  On-board LED of the anchor
//    short blink every cfg::anchor::LED_EVERY_N beacons  = alive, beaconing
//    fast blink                                          = not configured / radio error
// =============================================================================
#pragma once

#include <stdint.h>

namespace anchor_led {

void begin();
void beacon(uint32_t now);   // a beacon left
void error(uint32_t now);    // switch to the error pattern
void update(uint32_t now);   // call often

}  // namespace anchor_led
