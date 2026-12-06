// =============================================================================
//  text_view.h  -  What the app needs from a screen: 2 rows of 16 characters
// -----------------------------------------------------------------------------
//  Two implementations, picked at boot by what answers on I2C:
//    OledView  SSD1306 / SH1106 128x64 at 0x3C / 0x3D (2 rows in a large font)
//    LcdView   16x2 character LCD with a PCF8574 backpack at 0x27 / 0x3F
//  Both write a little per loop() pass (10 ms budget).
// =============================================================================
#pragma once

#include <stdint.h>

#include "screens.h"

class TextView {
public:
    virtual ~TextView() = default;
    virtual void set(const screens::Lines& l) = 0;             // cheap: stores the wanted text
    virtual void service(uint8_t max_ops) = 0;                 // writes a bounded part of it
    virtual void show_now(const char* r0, const char* r1) = 0; // blocking, setup() only
};
