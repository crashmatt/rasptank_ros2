#include "rasptank_hardware/gpio_chip.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#ifdef RASPTANK_HAVE_LGPIO
#include <lgpio.h>
#endif

namespace rasptank_hardware
{

#ifdef RASPTANK_HAVE_LGPIO

namespace
{
void check(int rc, const std::string & what)
{
  if (rc < 0) {
    throw std::runtime_error("lgpio: " + what + ": " + lguErrorText(rc));
  }
}
}  // namespace

bool GpioChip::available() {return true;}

GpioChip::~GpioChip() {close();}

void GpioChip::open(int chip)
{
  close();
  const int h = lgGpiochipOpen(chip);
  check(h, "cannot open gpiochip" + std::to_string(chip));
  handle_ = h;
}

void GpioChip::close()
{
  if (handle_ < 0) {
    return;
  }
  for (int gpio : claimed_) {
    lgTxPwm(handle_, gpio, 0, 0, 0, 0);  // stop PWM
    lgGpioWrite(handle_, gpio, 0);
    lgGpioFree(handle_, gpio);
  }
  claimed_.clear();
  lgGpiochipClose(handle_);
  handle_ = -1;
}

void GpioChip::claim_output(int gpio)
{
  check(lgGpioClaimOutput(handle_, 0, gpio, 0), "claim GPIO" + std::to_string(gpio));
  claimed_.insert(gpio);
}

void GpioChip::write(int gpio, int level)
{
  check(lgGpioWrite(handle_, gpio, level ? 1 : 0), "write GPIO" + std::to_string(gpio));
}

void GpioChip::pwm(int gpio, double frequency_hz, double duty)
{
  duty = std::clamp(duty, 0.0, 1.0);
  int rc = 0;
  if (duty <= 0.0) {
    // lgpio reports an error for stopping a PWM that isn't running.
    if (lgTxBusy(handle_, gpio, LG_TX_PWM) != 0) {
      rc = lgTxPwm(handle_, gpio, 0, 0, 0, 0);
    }
    // Always: stopping can leave the pin high, wherever the PWM was in its cycle.
    const int rc_low = lgGpioWrite(handle_, gpio, 0);
    if (rc >= 0) {
      rc = rc_low;
    }
  } else {
    rc = lgTxPwm(handle_, gpio, static_cast<float>(frequency_hz),
        static_cast<float>(duty * 100.0), 0, 0);
  }
  check(rc, "PWM GPIO" + std::to_string(gpio));
}

#else  // built without lgpio: mock mode only

bool GpioChip::available() {return false;}
GpioChip::~GpioChip() = default;
void GpioChip::open(int)
{
  throw std::runtime_error(
          "rasptank_hardware was built without lgpio (install liblgpio-dev and rebuild)");
}
void GpioChip::close() {}
void GpioChip::claim_output(int) {}
void GpioChip::write(int, int) {}
void GpioChip::pwm(int, double, double) {}

#endif

}  // namespace rasptank_hardware
