// Reads one track's MotorCalibration from its <joint> parameters in the URDF.
// Shared by TrackDriveSystem and the simulation, so both run the same settings.
#pragma once

#include <stdexcept>
#include <string>

#include "rasptank_hardware/mapping.hpp"
#include "rasptank_hardware/params.hpp"

namespace rasptank_hardware
{

inline MotorCalibration motor_calibration(const ParamMap & joint)
{
  const auto within = [&joint](const std::string & key, double fallback, double max) {
      const double v = param_double(joint, key, fallback);
      if (!(v >= 0.0 && v <= max)) {
        throw std::invalid_argument(
                "parameter '" + key + "' must be between 0 and " + std::to_string(max));
      }
      return v;
    };
  MotorCalibration c;
  c.max_velocity = param_double(joint, "max_wheel_velocity", c.max_velocity);
  if (!(c.max_velocity > 0.0)) {
    throw std::invalid_argument("parameter 'max_wheel_velocity' must be positive");
  }
  c.min_duty = within("min_duty", c.min_duty, 1.0);
  c.lowest_duty = within("lowest_duty", c.lowest_duty, 1.0);
  c.start_duty = within("start_duty", c.start_duty, 1.0);
  c.start_time = within("start_time", c.start_time, 0.5);  // a push, not a way to drive
  c.zero_threshold = within("zero_threshold", c.zero_threshold, 1.0);
  c.reversed = param_bool(joint, "reversed", false);
  return c;
}

}  // namespace rasptank_hardware
