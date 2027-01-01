// Minimal PCA9685 16-channel PWM driver over Linux i2c-dev.
// Port of pi_robot/drivers/PCA9685.py without the pigpio dependency.
#pragma once

#include <cstdint>
#include <string>

namespace rasptank_hardware
{

class Pca9685
{
public:
  Pca9685() = default;
  ~Pca9685();
  Pca9685(const Pca9685 &) = delete;
  Pca9685 & operator=(const Pca9685 &) = delete;

  // Opens e.g. "/dev/i2c-1" at address 0x40 and initialises the chip for 50 Hz. Outputs already
  // running at 50 Hz keep running. Throws std::runtime_error.
  void open(const std::string & device, int address);
  void close();
  bool is_open() const {return fd_ >= 0;}

  // 24..1526 Hz; servos use 50 Hz.
  void set_frequency(double hz);
  double frequency() const {return frequency_;}

  // channel 0..15, or -1 for all channels.
  void set_pulse_width_us(int channel, double us);
  void set_duty(int channel, double fraction);  // 0..1
  // The pulse that a channel puts out now, or 0 if it is off.
  double pulse_width_us(int channel);
  void all_off() {set_duty(-1, 0.0);}

private:
  void write_reg(uint8_t reg, uint8_t value);
  uint8_t read_reg(uint8_t reg);
  void write_block(uint8_t reg, const uint8_t * data, std::size_t len);

  int fd_ = -1;
  double frequency_ = 0.0;
  double period_us_ = 0.0;
};

}  // namespace rasptank_hardware
