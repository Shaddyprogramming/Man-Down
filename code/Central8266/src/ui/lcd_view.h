// =============================================================================
//  lcd_view.h  -  16x2 I2C LCD with a budgeted diff renderer
// -----------------------------------------------------------------------------
//  One character costs ~1.3 ms on a PCF8574 backpack at 100 kHz, a full
//  screen ~45 ms: far above the 10 ms budget of loop(). So:
//    set()     stores the wanted text (cheap)
//    service() writes at most LCD_MAX_OPS_PER_LOOP changed characters per
//              loop() pass (cursor moves count as one op)
//  Only changed characters are rewritten (the seconds counter touches 1-2).
//  Address 0x27 or 0x3F, probed at boot. Without an LCD the rest still runs.
// =============================================================================
#pragma once

#include <stdint.h>

#include "text_view.h"

class LiquidCrystal_I2C;

class LcdView : public TextView {
public:
    bool begin();
    bool present() const { return lcd_ != nullptr; }
    uint8_t address() const { return addr_; }

    void set(const screens::Lines& l) override;
    void service(uint8_t max_ops) override;

    // Blocking direct write, only for setup() (before the radio starts).
    void show_now(const char* r0, const char* r1) override;

private:
    LiquidCrystal_I2C* lcd_ = nullptr;
    uint8_t addr_ = 0;
    char    shown_[2][screens::COLS];
    char    want_[2][screens::COLS];
    int8_t  cur_row_ = -1;
    int8_t  cur_col_ = -1;
};
