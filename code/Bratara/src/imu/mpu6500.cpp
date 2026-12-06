// =============================================================================
//  mpu6500.cpp  -  MPU-6500 driver implementation
// =============================================================================
#include "mpu6500.h"

#include <Arduino.h>

#include "config.h"
#include "log.h"
#include "mpu6500_regs.h"

using namespace mpu6500;
namespace ct = cfg::tag;

static const char* MOD = "IMU";

bool Mpu6500::write_reg(uint8_t reg, uint8_t val) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    wire_->write(val);
    if (wire_->endTransmission() != 0) {
        i2c_errors_++;
        return false;
    }
    return true;
}

bool Mpu6500::read_regs(uint8_t reg, uint8_t* buf, uint8_t n) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) {
        i2c_errors_++;
        return false;
    }
    if (wire_->requestFrom(addr_, n) != n) {
        i2c_errors_++;
        return false;
    }
    for (uint8_t i = 0; i < n; ++i) buf[i] = (uint8_t)wire_->read();
    return true;
}

bool Mpu6500::write_verify(uint8_t reg, uint8_t val) {
    uint8_t rb = 0;
    if (!write_reg(reg, val) || !read_regs(reg, &rb, 1)) return false;
    if (rb != val) {
        LOGE(MOD, "reg 0x%02X wrote 0x%02X read 0x%02X", reg, val, rb);
        return false;
    }
    return true;
}

const char* Mpu6500::model_name() const {
    if (who_ == ct::IMU_WHOAMI_6500) return "MPU-6500";
    if (who_ == ct::IMU_WHOAMI_9250) return "MPU-9250";
    return "unknown";
}

bool Mpu6500::begin(TwoWire& wire, uint8_t addr) {
    wire_ = &wire;
    addr_ = addr;

    if (!read_regs(REG_WHO_AM_I, &who_, 1)) {
        LOGE(MOD, "no answer at 0x%02X (check SDA/SCL, AD0)", addr_);
        return false;
    }
    if (who_ != ct::IMU_WHOAMI_6500 && who_ != ct::IMU_WHOAMI_9250) {
        LOGE(MOD, "WHO_AM_I = 0x%02X, expected 0x70 (6500) or 0x71 (9250)", who_);
        return false;
    }

    // Full reset, then wake with PLL clock.
    write_reg(REG_PWR_MGMT_1, PWR_MGMT_1_RESET);
    delay(ct::IMU_RESET_WAIT_MS);

    bool ok = true;
    ok &= write_verify(REG_PWR_MGMT_1, ct::IMU_PWR_MGMT_1);
    ok &= write_verify(REG_PWR_MGMT_2, PWR_MGMT_2_ALL_ON);
    ok &= write_verify(REG_CONFIG, ct::IMU_CONFIG);
    ok &= write_verify(REG_SMPLRT_DIV, ct::IMU_SMPLRT_DIV);
    ok &= write_verify(REG_GYRO_CONFIG, ct::IMU_GYRO_CONFIG);
    ok &= write_verify(REG_ACCEL_CONFIG, ct::IMU_ACCEL_CONFIG);
    ok &= write_verify(REG_ACCEL_CONFIG2, ct::IMU_ACCEL_CONFIG2);
    ok &= write_verify(REG_INT_PIN_CFG, ct::IMU_INT_PIN_CFG);
    ok &= write_verify(REG_INT_ENABLE, ct::IMU_INT_ENABLE);

    // Clear any pending data-ready.
    uint8_t st = 0;
    read_regs(REG_INT_STATUS, &st, 1);

    if (ok) {
        LOGI(MOD, "%s ok (WHO_AM_I 0x%02X), %lu Hz, +-16 g, +-2000 dps",
             model_name(), who_, (unsigned long)ct::SAMPLE_HZ);
    }
    return ok;
}

bool Mpu6500::read(int16_t raw[6], int16_t* temp_raw) {
    uint8_t b[BURST_LEN];
    if (!read_regs(REG_ACCEL_XOUT_H, b, BURST_LEN)) return false;
    // Big-endian registers.
    raw[0] = (int16_t)((b[0] << 8) | b[1]);    // ax
    raw[1] = (int16_t)((b[2] << 8) | b[3]);    // ay
    raw[2] = (int16_t)((b[4] << 8) | b[5]);    // az
    if (temp_raw) *temp_raw = (int16_t)((b[6] << 8) | b[7]);
    raw[3] = (int16_t)((b[8] << 8) | b[9]);    // gx
    raw[4] = (int16_t)((b[10] << 8) | b[11]);  // gy
    raw[5] = (int16_t)((b[12] << 8) | b[13]);  // gz
    return true;
}
