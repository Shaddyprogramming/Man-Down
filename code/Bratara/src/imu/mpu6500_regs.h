// =============================================================================
//  mpu6500_regs.h  -  MPU-6500 / MPU-9250 register map (subset we use)
//  Values written to them live in config (cfg::tag::IMU_*).
// =============================================================================
#pragma once

#include <stdint.h>

namespace mpu6500 {

enum Reg : uint8_t {
    REG_SMPLRT_DIV    = 0x19,
    REG_CONFIG        = 0x1A,
    REG_GYRO_CONFIG   = 0x1B,
    REG_ACCEL_CONFIG  = 0x1C,
    REG_ACCEL_CONFIG2 = 0x1D,   // 6500 / 9250 only
    REG_INT_PIN_CFG   = 0x37,
    REG_INT_ENABLE    = 0x38,
    REG_INT_STATUS    = 0x3A,
    REG_ACCEL_XOUT_H  = 0x3B,   // burst: accel(6) temp(2) gyro(6) = 14 B
    REG_SIGNAL_PATH_RESET = 0x68,
    REG_USER_CTRL     = 0x6A,
    REG_PWR_MGMT_1    = 0x6B,
    REG_PWR_MGMT_2    = 0x6C,
    REG_WHO_AM_I      = 0x75,
};

constexpr uint8_t PWR_MGMT_1_RESET = 0x80;
constexpr uint8_t PWR_MGMT_2_ALL_ON = 0x00;
constexpr uint8_t BURST_LEN = 14;

}  // namespace mpu6500
