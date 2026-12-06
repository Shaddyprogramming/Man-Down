// =============================================================================
//  oled_view.cpp
// =============================================================================
#include "oled_view.h"

#include <U8g2lib.h>
#include <Wire.h>
#include <string.h>

#include "config.h"
#include "log.h"

namespace cr = cfg::rx;
static const char* MOD = "OLED";

static bool probe(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

bool OledView::begin() {
    memset(shown_, 0, sizeof(shown_));
    Wire.begin(cr::PIN_I2C_SDA, cr::PIN_I2C_SCL);
    if (probe(cr::OLED_ADDR_PRIMARY)) addr_ = cr::OLED_ADDR_PRIMARY;
    else if (probe(cr::OLED_ADDR_SECONDARY)) addr_ = cr::OLED_ADDR_SECONDARY;
    else return false;

    if (cr::OLED_SH1106) g_ = new U8G2_SH1106_128X64_NONAME_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, cr::PIN_I2C_SCL, cr::PIN_I2C_SDA);
    else g_ = new U8G2_SSD1306_128X64_NONAME_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, cr::PIN_I2C_SCL, cr::PIN_I2C_SDA);
    g_->setI2CAddress(addr_ * 2);   // U8g2 wants the 8-bit form
    g_->setBusClock(cr::OLED_I2C_HZ);
    g_->begin();
    g_->setFont(u8g2_font_t0_16_tf);   // 8 px wide: 16 characters = 128 px
    g_->clearDisplay();
    LOGI(MOD, "%s 128x64 at 0x%02X", cr::OLED_SH1106 ? "SH1106" : "SSD1306", addr_);
    return true;
}

void OledView::draw(const char* r0, const char* r1) {
    g_->clearBuffer();
    g_->drawStr(0, 21, r0);    // upper half (pages 0-3)
    g_->drawHLine(0, 31, 128);
    g_->drawStr(0, 53, r1);    // lower half (pages 4-7)
}

void OledView::set(const screens::Lines& l) {
    if (!g_) return;
    const bool c0 = memcmp(shown_[0], l.row[0], screens::COLS) != 0;
    const bool c1 = memcmp(shown_[1], l.row[1], screens::COLS) != 0;
    if (!c0 && !c1) return;
    memcpy(shown_[0], l.row[0], screens::COLS);
    memcpy(shown_[1], l.row[1], screens::COLS);
    shown_[0][screens::COLS] = shown_[1][screens::COLS] = '\0';
    draw(shown_[0], shown_[1]);
    if (c0) dirty_ |= 0x0F;
    if (c1) dirty_ |= 0xF0;
}

void OledView::service(uint8_t) {
    if (!g_ || !dirty_) return;
    for (uint8_t p = 0; p < 8; ++p) {
        if (!(dirty_ & (1u << p))) continue;
        g_->updateDisplayArea(0, p, 16, 1);   // one page per loop pass
        dirty_ &= (uint8_t)~(1u << p);
        return;
    }
}

void OledView::show_now(const char* r0, const char* r1) {
    if (!g_) return;
    draw(r0, r1);
    g_->sendBuffer();
    dirty_ = 0;
    memset(shown_, 0, sizeof(shown_));   // the next set() redraws for sure
}
