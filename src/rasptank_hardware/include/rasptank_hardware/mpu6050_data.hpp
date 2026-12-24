// Pure MPU6050 conversions: register settings and raw bytes to SI units. No I/O.
// Register values from the InvenSense MPU-6000/6050 register map, rev 4.2.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rasptank_hardware
{

using Vec3 = std::array<double, 3>;

// ACCEL_XOUT_H..GYRO_ZOUT_L: accel xyz, temperature, gyro xyz, big-endian int16.
using Mpu6050Frame = std::array<uint8_t, 14>;

struct ImuSample
{
  Vec3 accel{};  // m/s^2
  Vec3 gyro{};   // rad/s
};

struct Mpu6050Config
{
  int accel_range_g = 4;     // 2, 4, 8, 16
  int gyro_range_dps = 500;  // 250, 500, 1000, 2000
  int dlpf_hz = 20;          // 260, 184, 94, 44, 21/20, 10, 5 (accel bandwidth)
};

// corrected = (measured - offset) * scale, per axis.
struct AccelCalibration
{
  Vec3 offset{{0.0, 0.0, 0.0}};  // m/s^2
  Vec3 scale{{1.0, 1.0, 1.0}};
};

// AFS_SEL / FS_SEL (0..3); each step doubles the range.
inline int range_select(int range, int smallest, const char * what)
{
  for (int sel = 0; sel < 4; ++sel) {
    if (range == smallest << sel) {
      return sel;
    }
  }
  throw std::invalid_argument(
          std::string(what) + ": unsupported range " + std::to_string(range));
}

inline uint8_t accel_config_reg(int range_g)
{
  return static_cast<uint8_t>(range_select(range_g, 2, "accel_range_g") << 3);
}

inline uint8_t gyro_config_reg(int range_dps)
{
  return static_cast<uint8_t>(range_select(range_dps, 250, "gyro_range_dps") << 3);
}

inline uint8_t dlpf_config_reg(int hz)
{
  switch (hz) {
    case 260: return 0;
    case 184: return 1;
    case 94: return 2;
    case 44: return 3;
    case 21:
    case 20: return 4;
    case 10: return 5;
    case 5: return 6;
    default:
      throw std::invalid_argument("dlpf_hz: unsupported bandwidth " + std::to_string(hz));
  }
}

inline int16_t frame_word(const Mpu6050Frame & f, std::size_t index)
{
  return static_cast<int16_t>(
    static_cast<uint16_t>((f[2 * index] << 8) | f[2 * index + 1]));
}

// After a supply dip the chip resets into sleep mode and every register reads 0.
// A working sensor always sees noise, so an all-zero frame means "not measuring".
inline bool frame_is_asleep(const Mpu6050Frame & f)
{
  return std::all_of(f.begin(), f.end(), [](uint8_t b) {return b == 0;});
}

inline ImuSample convert_frame(
  const Mpu6050Frame & f, const Mpu6050Config & config, const AccelCalibration & cal)
{
  constexpr double G = 9.80665;
  const double accel_lsb = config.accel_range_g * G / 32768.0;
  const double gyro_lsb = config.gyro_range_dps * (M_PI / 180.0) / 32768.0;
  ImuSample s;
  for (std::size_t i = 0; i < 3; ++i) {
    s.accel[i] = (frame_word(f, i) * accel_lsb - cal.offset[i]) * cal.scale[i];
    s.gyro[i] = frame_word(f, 4 + i) * gyro_lsb;
  }
  return s;
}

}  // namespace rasptank_hardware
