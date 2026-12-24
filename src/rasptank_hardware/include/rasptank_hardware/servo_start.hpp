// Starts servos one at a time, so their inrush currents don't add up.
#pragma once

#include <cstddef>

namespace rasptank_hardware
{

class ServoStarter
{
public:
  void reset(double interval_s)
  {
    interval_ = interval_s;
    started_ = 0;
  }

  // Call once per control cycle. Returns how many servos may be driven, in order.
  // Adds at most one per call, so a stalled control loop can't start several at once.
  std::size_t update(double now_s, std::size_t count)
  {
    if (started_ < count && (started_ == 0 || now_s - last_start_ >= interval_)) {
      ++started_;
      last_start_ = now_s;
    }
    return started_;
  }

private:
  double interval_ = 0.0;
  double last_start_ = 0.0;
  std::size_t started_ = 0;
};

}  // namespace rasptank_hardware
