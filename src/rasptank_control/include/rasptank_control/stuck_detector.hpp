// Notices that the robot is told to turn but doesn't. No ROS, so it can be unit tested.
#pragma once

#include <cmath>

namespace rasptank_control
{

struct StuckLimits
{
  double min_command = 0.3;  // rad/s. Gentler turns are not judged
  double min_rate = 0.1;     // rad/s. Turning slower than this counts as not turning
  double time = 1.0;         // s of not turning before the tracks are stopped. 0 = never
};

class StuckDetector
{
public:
  explicit StuckDetector(const StuckLimits & limits = {})
  : limits_(limits) {}

  void reset() {not_turning_for_ = 0.0; stuck_ = false;}

  // commanded, measured: turn rate in rad/s. Stays true until reset().
  bool step(double commanded, double measured, double dt)
  {
    const bool not_turning =
      std::abs(commanded) >= limits_.min_command && std::abs(measured) < limits_.min_rate;
    not_turning_for_ = not_turning ? not_turning_for_ + dt : 0.0;
    stuck_ = stuck_ || (limits_.time > 0.0 && not_turning_for_ >= limits_.time);
    return stuck_;
  }

  bool stuck() const {return stuck_;}

private:
  StuckLimits limits_;
  double not_turning_for_ = 0.0;
  bool stuck_ = false;
};

}  // namespace rasptank_control
