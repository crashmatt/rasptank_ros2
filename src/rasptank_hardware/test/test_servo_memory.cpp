#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>

#include "rasptank_hardware/mapping.hpp"
#include "rasptank_hardware/servo_memory.hpp"

using namespace rasptank_hardware;  // NOLINT

namespace
{
std::string temporary()
{
  const auto d = std::filesystem::temp_directory_path() / ("servo_memory_" + std::to_string(::getpid()));
  std::filesystem::remove_all(d);
  return (d / "servos.txt").string();
}
}  // namespace

TEST(ServoMemory, ComesBack)
{
  const auto path = temporary();
  EXPECT_TRUE(load_pulses(path).empty());
  ASSERT_TRUE(save_pulses(path, {{0, 1488.0}, {1, 2194.5}}));
  ASSERT_TRUE(save_pulses(path, {{0, 1500.0}, {1, 2194.5}}));
  const auto p = load_pulses(path);
  ASSERT_EQ(p.size(), 2u);
  EXPECT_NEAR(p.at(0), 1500.0, 0.01);
  EXPECT_NEAR(p.at(1), 2194.5, 0.01);
}

TEST(ServoMemory, IgnoresNonsense)
{
  const auto path = temporary();
  ASSERT_TRUE(save_pulses(path, {{2, 1200.0}}));
  std::ofstream(path, std::ios::app) << "hello\n3\n4 9000\n17 1500\n-1 1500\n5 nan\n";
  EXPECT_EQ(load_pulses(path).size(), 1u);
  EXPECT_FALSE(save_pulses("/proc/nowhere/servos.txt", {{0, 1500.0}}));
}

TEST(ServoMemory, PulseGivesTheAngleBack)
{
  ServoCalibration c;
  c.min_us = 800;
  c.max_us = 2200;
  c.angle_range_deg = 121;
  c.center_offset_us = -167;
  for (const int direction : {1, -1}) {
    c.direction = direction;
    for (const double deg : {-20.0, 0.0, 31.5}) {
      EXPECT_NEAR(pulse_us_to_servo_angle_deg(c, servo_angle_deg_to_pulse_us(c, deg)), deg, 1e-6);
    }
  }
}
