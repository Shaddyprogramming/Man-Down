// =============================================================================
//  mpu6500.h  -  Hand-written MPU-6500 driver (no external library)
// -----------------------------------------------------------------------------
//  We control rate, ranges and the data-ready interrupt exactly; they must be
//  identical to the training setup (25 Hz, +-16 g, +-2000 dps, DLPF ~10 Hz).
// =============================================================================
#pragma once

#include <Wire.h>
#include <stdint.h>

class Mpu6500 {
public:
    // Reset + configure. Returns false if WHO_AM_I is not 0x70 / 0x71 or a
    // register does not read back.
    bool begin(TwoWire& wire, uint8_t addr);

    // One burst read of 14 B from ACCEL_XOUT_H. Also clears the INT line
    // (INT_PIN_CFG = INT_ANYRD_2CLEAR). raw order: ax ay az gx gy gz.
    bool read(int16_t raw[6], int16_t* temp_raw = nullptr);

    uint8_t     who_am_i() const { return who_; }
    const char* model_name() const;
    uint32_t    i2c_errors() const { return i2c_errors_; }

private:
    bool write_reg(uint8_t reg, uint8_t val);
    bool read_regs(uint8_t reg, uint8_t* buf, uint8_t n);
    bool write_verify(uint8_t reg, uint8_t val);

    TwoWire* wire_ = nullptr;
    uint8_t  addr_ = 0;
    uint8_t  who_  = 0;
    uint32_t i2c_errors_ = 0;
};
