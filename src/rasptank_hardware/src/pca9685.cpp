#include "rasptank_hardware/pca9685.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace rasptank_hardware
{
namespace
{
constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t MODE2 = 0x01;
constexpr uint8_t PRESCALE = 0xFE;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr uint8_t ALL_LED_ON_L = 0xFA;

constexpr uint8_t RESTART = 1 << 7;
constexpr uint8_t AI = 1 << 5;
constexpr uint8_t SLEEP = 1 << 4;
constexpr uint8_t ALLCALL = 1 << 0;
constexpr uint8_t OCH = 1 << 3;
constexpr uint8_t OUTDRV = 1 << 2;

constexpr double OSC_HZ = 25'000'000.0;

void settle() {std::this_thread::sleep_for(std::chrono::microseconds(500));}

std::runtime_error io_error(const std::string & what)
{
  return std::runtime_error("PCA9685: " + what + ": " + std::strerror(errno));
}
}  // namespace

Pca9685::~Pca9685() {close();}

void Pca9685::open(const std::string & device, int address)
{
  close();
  fd_ = ::open(device.c_str(), O_RDWR);
  if (fd_ < 0) {
    throw io_error("cannot open " + device);
  }
  if (::ioctl(fd_, I2C_SLAVE, address) < 0) {
    const auto err = io_error("cannot select address " + std::to_string(address));
    close();
    throw err;
  }
  write_reg(MODE1, AI | ALLCALL);
  write_reg(MODE2, OCH | OUTDRV);
  settle();
  const uint8_t mode = read_reg(MODE1);
  write_reg(MODE1, mode & ~SLEEP);  // wake
  settle();
  set_frequency(50.0);
}

void Pca9685::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void Pca9685::set_frequency(double hz)
{
  const int prescale =
    std::clamp(static_cast<int>(std::lround(OSC_HZ / (4096.0 * hz)) - 1), 3, 255);
  frequency_ = (OSC_HZ / 4096.0) / (prescale + 1);
  period_us_ = 1'000'000.0 / frequency_;
  const uint8_t mode = read_reg(MODE1) & ~RESTART;
  if (read_reg(PRESCALE) == prescale && !(mode & SLEEP)) {
    return;  // already running at this frequency: don't interrupt servos that are holding
  }
  all_off();  // pulses set at another frequency would come out at the wrong width
  write_reg(MODE1, mode | SLEEP);  // prescale can only be set while asleep
  write_reg(PRESCALE, static_cast<uint8_t>(prescale));
  write_reg(MODE1, mode & ~SLEEP);
  settle();
  write_reg(MODE1, (mode & ~SLEEP) | RESTART);
}

void Pca9685::set_pulse_width_us(int channel, double us)
{
  if (period_us_ <= 0.0) {
    throw std::runtime_error("PCA9685: frequency not set");
  }
  set_duty(channel, us / period_us_);
}

double Pca9685::pulse_width_us(int channel)
{
  const uint8_t reg = static_cast<uint8_t>(LED0_ON_L + 4 * channel + 2);
  const int low = read_reg(reg), high = read_reg(reg + 1);
  return high & 0x10 ? 0.0 : ((high & 0x0F) << 8 | low) * period_us_ / 4096.0;
}

void Pca9685::set_duty(int channel, double fraction)
{
  const long steps = std::lround(fraction * 4096.0);
  uint16_t on = 0;
  uint16_t off = 0;
  if (steps <= 0) {
    off = 4096;  // full-off bit
  } else if (steps >= 4096) {
    on = 4096;  // full-on bit
  } else {
    off = static_cast<uint16_t>(steps);
  }
  const uint8_t data[4] = {
    static_cast<uint8_t>(on & 0xFF), static_cast<uint8_t>(on >> 8),
    static_cast<uint8_t>(off & 0xFF), static_cast<uint8_t>(off >> 8)};
  const uint8_t reg = (channel >= 0 && channel <= 15) ?
    static_cast<uint8_t>(LED0_ON_L + 4 * channel) : ALL_LED_ON_L;
  write_block(reg, data, sizeof(data));
}

void Pca9685::write_reg(uint8_t reg, uint8_t value)
{
  write_block(reg, &value, 1);
}

uint8_t Pca9685::read_reg(uint8_t reg)
{
  if (::write(fd_, &reg, 1) != 1) {
    throw io_error("register select failed");
  }
  uint8_t value = 0;
  if (::read(fd_, &value, 1) != 1) {
    throw io_error("register read failed");
  }
  return value;
}

void Pca9685::write_block(uint8_t reg, const uint8_t * data, std::size_t len)
{
  uint8_t buf[8];
  if (len + 1 > sizeof(buf)) {
    throw std::runtime_error("PCA9685: block too long");
  }
  buf[0] = reg;
  std::memcpy(buf + 1, data, len);
  if (::write(fd_, buf, len + 1) != static_cast<ssize_t>(len + 1)) {
    throw io_error("register write failed");
  }
}

}  // namespace rasptank_hardware
