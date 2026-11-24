#pragma once
// Pure-C++ MPU6050 burst decode (copied from the serial firmware's
// include/imu_codec.h, reply formatting dropped). No Arduino dependencies.
#include <cstdint>

#include "config.h"

namespace imu_codec {

// Decode one 14-byte MPU burst (0x3B..0x48): accel XYZ, temp, gyro XYZ.
// Configured ranges are +/-4 g / +/-500 dps. WHO selects the datasheet
// temperature conversion: MPU6050 (0x68) versus MPU6500/9250 (0x70/0x71).
inline void decode(const uint8_t raw[14], uint8_t who, float accel_mps2[3],
                   float gyro_rad_s[3], float& temp_c) {
  const auto s16 = [](int hi, int lo) {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
  };
  for (int i = 0; i < 3; ++i) {
    const float g = static_cast<float>(s16(raw[2 * i], raw[2 * i + 1])) /
                    cfg::IMU_ACCEL_LSB_PER_G;
    accel_mps2[i] = g * cfg::IMU_G_MPS2;
  }
  const bool mpu6050 = who == 0x68;
  temp_c = static_cast<float>(s16(raw[6], raw[7])) /
               (mpu6050 ? cfg::IMU_TEMP_LSB_PER_C : cfg::IMU_6500_TEMP_LSB_PER_C) +
           (mpu6050 ? cfg::IMU_TEMP_OFFSET_C : cfg::IMU_6500_TEMP_OFFSET_C);
  for (int i = 0; i < 3; ++i) {
    const float dps = static_cast<float>(s16(raw[8 + 2 * i], raw[9 + 2 * i])) /
                      cfg::IMU_GYRO_LSB_PER_DPS;
    gyro_rad_s[i] = dps * cfg::IMU_DEG_TO_RAD;
  }
}

}  // namespace imu_codec
