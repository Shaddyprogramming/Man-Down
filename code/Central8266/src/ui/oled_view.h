// =============================================================================
//  oled_view.h  -  128x64 I2C OLED (SSD1306 or SH1106) through U8g2
// -----------------------------------------------------------------------------
//  The same 2 x 16 characters as the LCD, in an 8x16 font: row 0 on the upper
//  half, row 1 on the lower half. A full screen is 1 KB = ~26 ms at 400 kHz,
//  too long for one loop() pass, so the changed half is sent one 128-byte page
//  (8 pixel rows) per service() call: ~3 ms each.
// =============================================================================
#pragma once

#include <stdint.h>

#include "text_view.h"

class U8G2;

class OledView : public TextView {
public:
    bool begin();   // false: no OLED answered on I2C
    uint8_t address() const { return addr_; }

    void set(const screens::Lines& l) override;
    void service(uint8_t max_ops) override;
    void show_now(const char* r0, const char* r1) override;

private:
    void draw(const char* r0, const char* r1);

    U8G2*   g_ = nullptr;
    uint8_t addr_ = 0;
    uint8_t dirty_ = 0;   // bit i: page i (8 pixel rows) still to send
    char    shown_[2][screens::COLS + 1];
};
