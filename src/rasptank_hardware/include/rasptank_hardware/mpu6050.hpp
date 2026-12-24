// Minimal MPU6050 driver over Linux i2c-dev.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "rasptank_hardware/mpu6050_data.hpp"

namespace rasptank_hardware
{

class Mpu6050
{
public:
  Mpu6050() = default;
  ~Mpu6050();
  Mpu6050(const Mpu6050 &) = delete;
  Mpu6050 & operator=(const Mpu6050 &) = delete;

  // Opens the bus, resets and configures the chip. Throws std::runtime_error, or
  // std::invalid_argument for an unsupported range. Takes about 0.2 s.
  void open(const std::string & device, int address, const Mpu6050Config & config);
  void close();
  bool is_open() const {return fd_ >= 0;}

  // 0x68 on a genuine MPU6050; clones report other values.
  uint8_t who_am_i() const {return who_am_i_;}

  // One burst, so all axes come from the same sample. Throws std::runtime_error.
  Mpu6050Frame read_frame();

private:
  void write_reg(uint8_t reg, uint8_t value);
  void read_block(uint8_t reg, uint8_t * data, std::size_t len);

  int fd_ = -1;
  int address_ = 0x68;
  uint8_t who_am_i_ = 0;
};

}  // namespace rasptank_hardware
