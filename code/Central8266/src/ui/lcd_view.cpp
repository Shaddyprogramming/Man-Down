// =============================================================================
//  lcd_view.cpp
// =============================================================================
#include "lcd_view.h"

#include <LiquidCrystal_I2C.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "log.h"

namespace cr = cfg::rx;
static const char* MOD = "LCD";

static bool probe(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

bool LcdView::begin() {
    memset(shown_, ' ', sizeof(shown_));
    memset(want_, ' ', sizeof(want_));
    Wire.begin(cr::PIN_I2C_SDA, cr::PIN_I2C_SCL);
    Wire.setClock(cr::LCD_I2C_HZ);

    if (probe(cr::LCD_ADDR_PRIMARY)) addr_ = cr::LCD_ADDR_PRIMARY;
    else if (probe(cr::LCD_ADDR_SECONDARY)) addr_ = cr::LCD_ADDR_SECONDARY;
    else {
        LOGE(MOD, "no LCD at 0x%02X / 0x%02X (run tools/i2c_scan)", cr::LCD_ADDR_PRIMARY, cr::LCD_ADDR_SECONDARY);
        return false;
    }

    lcd_ = new LiquidCrystal_I2C(addr_, cr::LCD_COLS, cr::LCD_ROWS);
    lcd_->init();                          // calls Wire.begin() with the default pins (= ours)
    Wire.setClock(cr::LCD_I2C_HZ);
    lcd_->backlight();
    lcd_->clear();
    cur_row_ = cur_col_ = -1;
    LOGI(MOD, "LCD 16x2 at 0x%02X", addr_);
    return true;
}

void LcdView::set(const screens::Lines& l) {
    for (int r = 0; r < 2; ++r) memcpy(want_[r], l.row[r], screens::COLS);
}

void LcdView::service(uint8_t max_ops) {
    if (!lcd_) return;
    uint8_t ops = 0;
    for (int r = 0; r < 2 && ops < max_ops; ++r) {
        for (int c = 0; c < screens::COLS && ops < max_ops; ++c) {
            if (want_[r][c] == shown_[r][c]) continue;
            if (cur_row_ != r || cur_col_ != c) {
                lcd_->setCursor((uint8_t)c, (uint8_t)r);
                ++ops;
                if (ops >= max_ops) {
                    cur_row_ = (int8_t)r;
                    cur_col_ = (int8_t)c;
                    return;
                }
            }
            lcd_->write((uint8_t)want_[r][c]);
            ++ops;
            shown_[r][c] = want_[r][c];
            cur_row_ = (int8_t)r;
            cur_col_ = (int8_t)(c + 1 < screens::COLS ? c + 1 : -1);   // past the edge: unknown
            if (cur_col_ < 0) cur_row_ = -1;
        }
    }
}

void LcdView::show_now(const char* r0, const char* r1) {
    screens::Lines l;
    snprintf(l.row[0], sizeof(l.row[0]), "%-16.16s", r0);
    snprintf(l.row[1], sizeof(l.row[1]), "%-16.16s", r1);
    set(l);
    service(2 * screens::COLS + 2);
}
