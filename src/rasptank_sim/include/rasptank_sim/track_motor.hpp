// How one real track responds to the drive command: L298 duty in, belt speed out.
#pragma once

#include <algorithm>
#include <cmath>

#include "rasptank_hardware/mapping.hpp"

namespace rasptank_sim
{

struct TrackFriction
{
  double static_duty = 0.0;    // stiction: duty needed to start a stopped track
  double kinetic_duty = 0.0;   // running friction: duty lost while moving
  double time_constant = 0.05;  // s, speed response while moving
};

class TrackMotor
{
public:
  TrackMotor(const rasptank_hardware::MotorCalibration & driver, const TrackFriction & friction)
  : driver_(driver), friction_(friction)
  {
    friction_.kinetic_duty = std::clamp(friction_.kinetic_duty, 0.0, 0.99);
    friction_.static_duty = std::max(friction_.static_duty, friction_.kinetic_duty);
  }

  // command: sprocket velocity from the drive controller (rad/s). Returns the real one.
  double step(double command, double dt)
  {
    // Same mapping as the driver on the robot, including its min_duty compensation.
    const auto out = rasptank_hardware::velocity_to_motor_output(driver_, command);
    if (speed_ == 0.0 && out.duty <= friction_.static_duty) {
      return speed_;  // stuck
    }
    const double target = out.direction * driver_.max_velocity *
      std::max(0.0, out.duty - friction_.kinetic_duty) / (1.0 - friction_.kinetic_duty);
    const double previous = speed_;
    speed_ += (target - speed_) * std::min(1.0, dt / friction_.time_constant);
    const bool reversed = previous * speed_ < 0.0;
    const bool stopped = target == 0.0 && std::abs(speed_) < 0.02 * driver_.max_velocity;
    if (reversed || stopped) {
      speed_ = 0.0;  // came to rest: stiction applies again
    }
    return speed_;
  }

private:
  rasptank_hardware::MotorCalibration driver_;
  TrackFriction friction_;
  double speed_ = 0.0;
};

}  // namespace rasptank_sim
