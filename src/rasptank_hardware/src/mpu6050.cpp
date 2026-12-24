#include "rasptank_hardware/mpu6050.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace rasptank_hardware
{
namespace
{
constexpr uint8_t CONFIG = 0x1A;
constexpr uint8_t GYRO_CONFIG = 0x1B;
constexpr uint8_t ACCEL_CONFIG = 0x1C;
constexpr uint8_t ACCEL_XOUT_H = 0x3B;
constexpr uint8_t PWR_MGMT_1 = 0x6B;
constexpr uint8_t WHO_AM_I = 0x75;

constexpr uint8_t DEVICE_RESET = 1 << 7;
constexpr uint8_t CLKSEL_PLL_XGYRO = 1;  // steadier than the internal oscillator

void sleep_ms(int ms) {std::this_thread::sleep_for(std::chrono::milliseconds(ms));}

std::runtime_error io_error(const std::string & what)
{
  return std::runtime_error("MPU6050: " + what + ": " + std::strerror(errno));
}
}  // namespace

Mpu6050::~Mpu6050() {close();}

void Mpu6050::open(const std::string & device, int address, const Mpu6050Config & config)
{
  close();
  const uint8_t dlpf = dlpf_config_reg(config.dlpf_hz);
  const uint8_t gyro = gyro_config_reg(config.gyro_range_dps);
  const uint8_t accel = accel_config_reg(config.accel_range_g);

  address_ = address;
  fd_ = ::open(device.c_str(), O_RDWR);
  if (fd_ < 0) {
    throw io_error("cannot open " + device);
  }
  try {
    read_block(WHO_AM_I, &who_am_i_, 1);
    write_reg(PWR_MGMT_1, DEVICE_RESET);
    sleep_ms(100);
    write_reg(PWR_MGMT_1, CLKSEL_PLL_XGYRO);  // also clears sleep
    sleep_ms(50);  // gyro start-up takes 30 ms
    write_reg(CONFIG, dlpf);
    write_reg(GYRO_CONFIG, gyro);
    write_reg(ACCEL_CONFIG, accel);
    sleep_ms(50);  // let the low-pass filter fill
  } catch (...) {
    close();
    throw;
  }
}

void Mpu6050::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

Mpu6050Frame Mpu6050::read_frame()
{
  Mpu6050Frame frame{};
  read_block(ACCEL_XOUT_H, frame.data(), frame.size());
  return frame;
}

void Mpu6050::write_reg(uint8_t reg, uint8_t value)
{
  uint8_t buf[2] = {reg, value};
  i2c_msg msg{static_cast<__u16>(address_), 0, sizeof(buf), buf};
  i2c_rdwr_ioctl_data xfer{&msg, 1};
  if (::ioctl(fd_, I2C_RDWR, &xfer) < 0) {
    throw io_error("register write failed");
  }
}

void Mpu6050::read_block(uint8_t reg, uint8_t * data, std::size_t len)
{
  // Register select and read joined by a repeated start, so nothing gets in between.
  i2c_msg msgs[2] = {
    {static_cast<__u16>(address_), 0, 1, &reg},
    {static_cast<__u16>(address_), I2C_M_RD, static_cast<__u16>(len), data}};
  i2c_rdwr_ioctl_data xfer{msgs, 2};
  if (::ioctl(fd_, I2C_RDWR, &xfer) < 0) {
    throw io_error("register read failed");
  }
}

}  // namespace rasptank_hardware
