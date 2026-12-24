// Ultrasonic rangefinder (HC-SR04 type): echo pulse length to distance. No I/O.
#pragma once

#include <limits>

namespace rasptank_hardware
{

constexpr double SPEED_OF_SOUND = 343.0;  // m/s at 20 C, changes 0.18 % per degree

// The echo pin stays high for the time sound takes there and back.
// Follows REP 117: +inf when nothing is in range, -inf when something is too close to measure.
inline double echo_to_range(double pulse_s, double min_range, double max_range)
{
  const double range = pulse_s * SPEED_OF_SOUND / 2.0;
  if (range > max_range) {
    return std::numeric_limits<double>::infinity();
  }
  if (range < min_range) {
    return -std::numeric_limits<double>::infinity();
  }
  return range;
}

}  // namespace rasptank_hardware
