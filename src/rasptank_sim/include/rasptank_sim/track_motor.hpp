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
  double kinetic_duty = 0.0;   // where the line of speed against duty reaches zero
  double time_constant = 0.05;  // s, speed response while moving
  double stall_duty = 0.0;     // a moving track stops below this
  double max_velocity = 0.0;   // sprocket rad/s at full duty; 0 = what the driver assumes
};

class TrackMotor
{
public:
  TrackMotor(const rasptank_hardware::MotorCalibration & driver, const TrackFriction & friction)
  : driver_(driver),
    max_velocity_(friction.max_velocity > 0.0 ? friction.max_velocity : driver.max_velocity),
    friction_(friction)
  {
    friction_.kinetic_duty = std::clamp(friction_.kinetic_duty, 0.0, 0.99);
    friction_.stall_duty = std::max(friction_.stall_duty, friction_.kinetic_duty);
    friction_.static_duty = std::max(friction_.static_duty, friction_.stall_duty);
  }

  // command: sprocket velocity from the drive controller (rad/s). Returns the real one.
  // load: extra duty needed right now, for dragging the tracks sideways in a turn.
  double step(double command, double dt, double load = 0.0)
  {
    // The same code as the driver on the robot, starting push included.
    const auto out = driver_.step(command, dt);
    if (speed_ == 0.0 && out.duty <= friction_.static_duty + load) {
      return speed_;  // stuck
    }
    const double kinetic = std::min(friction_.kinetic_duty + load, 0.99);
    const double target = out.duty <= friction_.stall_duty + load ? 0.0 :
      out.direction * max_velocity_ * (out.duty - kinetic) / (1.0 - kinetic);
    const double previous = speed_;
    speed_ += (target - speed_) * std::min(1.0, dt / friction_.time_constant);
    const bool reversed = previous * speed_ < 0.0;
    const bool stopped = target == 0.0 && std::abs(speed_) < 0.02 * max_velocity_;
    if (reversed || stopped) {
      speed_ = 0.0;  // came to rest: stiction applies again
    }
    return speed_;
  }

private:
  rasptank_hardware::TrackMotorDriver driver_;
  double max_velocity_;
  TrackFriction friction_;
  double speed_ = 0.0;
};

}  // namespace rasptank_sim
