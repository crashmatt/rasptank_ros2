#include <gtest/gtest.h>

#include "rasptank_hardware/mpu6050_data.hpp"

using namespace rasptank_hardware;  // NOLINT

Mpu6050Frame frame(std::array<int, 7> words)
{
  Mpu6050Frame f{};
  for (std::size_t i = 0; i < words.size(); ++i) {
    const auto w = static_cast<uint16_t>(static_cast<int16_t>(words[i]));
    f[2 * i] = static_cast<uint8_t>(w >> 8);
    f[2 * i + 1] = static_cast<uint8_t>(w & 0xFF);
  }
  return f;
}

TEST(Mpu6050, RegisterValuesMatchDatasheet)
{
  EXPECT_EQ(accel_config_reg(2), 0x00);
  EXPECT_EQ(accel_config_reg(4), 0x08);
  EXPECT_EQ(accel_config_reg(16), 0x18);
  EXPECT_EQ(gyro_config_reg(250), 0x00);
  EXPECT_EQ(gyro_config_reg(500), 0x08);
  EXPECT_EQ(gyro_config_reg(2000), 0x18);
  EXPECT_EQ(dlpf_config_reg(44), 3);
  EXPECT_EQ(dlpf_config_reg(20), 4);
}

TEST(Mpu6050, RejectsUnsupportedSettings)
{
  EXPECT_THROW(accel_config_reg(3), std::invalid_argument);
  EXPECT_THROW(gyro_config_reg(0), std::invalid_argument);
  EXPECT_THROW(dlpf_config_reg(50), std::invalid_argument);
}

TEST(Mpu6050, ConvertsToSiUnits)
{
  // 4 g: 8192 LSB/g. 500 dps: 65.536 LSB/dps. Temperature (word 3) must be skipped.
  const auto s = convert_frame(frame({0, -4096, 8192, 1234, 6554, 0, -32768}), {4, 500, 20}, {});
  EXPECT_DOUBLE_EQ(s.accel[0], 0.0);
  EXPECT_NEAR(s.accel[1], -9.80665 / 2, 1e-9);
  EXPECT_NEAR(s.accel[2], 9.80665, 1e-9);
  EXPECT_NEAR(s.gyro[0], 100.0 * M_PI / 180.0, 1e-3);
  EXPECT_DOUBLE_EQ(s.gyro[1], 0.0);
  EXPECT_NEAR(s.gyro[2], -500.0 * M_PI / 180.0, 1e-9);
}

TEST(Mpu6050, ScaleFollowsRange)
{
  const auto s = convert_frame(frame({0, 0, 2048, 0, 0, 0, 16384}), {16, 2000, 20}, {});
  EXPECT_NEAR(s.accel[2], 9.80665, 1e-9);
  EXPECT_NEAR(s.gyro[2], 1000.0 * M_PI / 180.0, 1e-9);
}

TEST(Mpu6050, AppliesAccelCalibration)
{
  AccelCalibration cal;
  cal.offset = {0.0, 0.0, 0.80665};
  cal.scale = {1.0, 1.0, 2.0};
  const auto s = convert_frame(frame({0, 0, 8192, 0, 0, 0, 0}), {4, 500, 20}, cal);
  EXPECT_NEAR(s.accel[2], 18.0, 1e-9);
}

TEST(Mpu6050, DetectsSleepingChip)
{
  EXPECT_TRUE(frame_is_asleep(frame({0, 0, 0, 0, 0, 0, 0})));
  EXPECT_FALSE(frame_is_asleep(frame({0, 0, 0, 0, 0, 0, -1})));
}
