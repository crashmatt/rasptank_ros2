// Thin RAII wrapper over lgpio (works on Ubuntu and on Pi 5, unlike pigpio).
// When the package is built without liblgpio-dev, open() throws, so only mock mode works.
#pragma once

#include <set>

namespace rasptank_hardware
{

class GpioChip
{
public:
  GpioChip() = default;
  ~GpioChip();
  GpioChip(const GpioChip &) = delete;
  GpioChip & operator=(const GpioChip &) = delete;

  static bool available();  // built with lgpio support

  void open(int chip);  // gpiochip number: 0 on Pi 4 (and current Pi 5 kernels)
  void close();         // drives claimed pins low and releases them
  bool is_open() const {return handle_ >= 0;}

  void claim_output(int gpio);       // BCM numbering, starts low
  void write(int gpio, int level);   // 0 or 1
  void pwm(int gpio, double frequency_hz, double duty);  // duty 0..1, software PWM

private:
  int handle_ = -1;
  std::set<int> claimed_;
};

}  // namespace rasptank_hardware
