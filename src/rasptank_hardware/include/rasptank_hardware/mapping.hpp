// Pure conversion functions shared by the hardware plugins.
// Kept free of ROS and I/O so they can be unit tested on any machine.
#pragma once

#include <algorithm>
#include <cmath>

namespace rasptank_hardware
{

// ---------------------------------------------------------------- servos ---

// Calibration for one hobby servo on the PCA9685.
// Same model as pi_robot/modules/servos.py so existing calibration values carry over.
struct ServoCalibration
{
  double min_us = 1000.0;          // pulse width at one end of travel
  double max_us = 2000.0;          // pulse width at the other end
  double angle_range_deg = 180.0;  // travel between min_us and max_us
  double center_offset_us = 0.0;   // trim added at 0 deg
  int direction = 1;               // +1 or -1
  double min_limit_deg = -90.0;    // software joint limits
  double max_limit_deg = 90.0;
};

inline double clamp_servo_angle_deg(const ServoCalibration & c, double deg)
{
  return std::clamp(deg, c.min_limit_deg, c.max_limit_deg);
}

// Pulse width (us) -> joint angle (deg), not limited.
inline double pulse_us_to_servo_angle_deg(const ServoCalibration & c, double us)
{
  return (us - 0.5 * (c.min_us + c.max_us) - c.center_offset_us) * c.direction * c.angle_range_deg /
         (c.max_us - c.min_us);
}

// Joint angle (deg, 0 = centre) -> pulse width (us), limited to the safe range.
inline double servo_angle_deg_to_pulse_us(const ServoCalibration & c, double deg)
{
  deg = clamp_servo_angle_deg(c, deg);
  const double us = (deg * c.direction / c.angle_range_deg) * (c.max_us - c.min_us) +
    0.5 * (c.min_us + c.max_us) + c.center_offset_us;
  return std::clamp(us, c.min_us, c.max_us);
}

// ---------------------------------------------------------------- tracks ---

// Output for one L298 channel: direction pins plus enable-pin PWM duty.
struct MotorOutput
{
  int direction = 0;  // +1 forward, -1 reverse, 0 stopped (both direction pins low)
  double duty = 0.0;  // 0..1

  bool operator==(const MotorOutput & o) const
  {
    return direction == o.direction && duty == o.duty;
  }
  bool operator!=(const MotorOutput & o) const {return !(*this == o);}
};

struct MotorCalibration
{
  double max_velocity = 10.0;   // rad/s of the drive sprocket at 100% duty (measure!)
  double min_duty = 0.0;        // where the line of speed against duty reaches zero speed
  double lowest_duty = 0.0;     // a moving track stalls below this duty; 0 = no limit
  double start_duty = 0.0;      // stiction: duty that reliably starts a stopped track
  double start_time = 0.0;      // s, how long to apply start_duty when starting; 0 = off
  double zero_threshold = 0.02;  // |cmd|/max_velocity below this is treated as stop
  bool reversed = false;        // motor wired backwards
};

// Sprocket velocity command (rad/s) -> L298 output. Open loop: there are no encoders.
// Non-zero commands are rescaled into [min_duty, 1] to compensate for the motor deadband.
inline MotorOutput velocity_to_motor_output(const MotorCalibration & c, double velocity)
{
  if (!std::isfinite(velocity) || c.max_velocity <= 0.0) {
    return {};
  }
  double n = std::clamp(velocity / c.max_velocity, -1.0, 1.0);
  if (c.reversed) {
    n = -n;
  }
  const double magnitude = std::abs(n);
  if (magnitude < c.zero_threshold) {
    return {};
  }
  const double min_duty = std::clamp(c.min_duty, 0.0, 1.0);
  const double duty = std::max(min_duty + (1.0 - min_duty) * magnitude, c.lowest_duty);
  return {n > 0.0 ? 1 : -1, std::clamp(duty, 0.0, 1.0)};
}

// Slowest speed the track can keep up, because of lowest_duty.
inline double slowest_velocity(const MotorCalibration & c)
{
  if (c.min_duty >= 1.0) {
    return 0.0;
  }
  return c.max_velocity *
         std::clamp((c.lowest_duty - c.min_duty) / (1.0 - c.min_duty), 0.0, 1.0);
}

// Velocity the track is assumed to have after a command (limits and deadband applied).
inline double achieved_velocity(const MotorCalibration & c, double velocity)
{
  if (!std::isfinite(velocity) || c.max_velocity <= 0.0) {
    return 0.0;
  }
  const double v = std::clamp(velocity, -c.max_velocity, c.max_velocity);
  if (std::abs(v) / c.max_velocity < c.zero_threshold) {
    return 0.0;
  }
  return std::copysign(std::max(std::abs(v), slowest_velocity(c)), v);
}

// Adds the starting push: at least start_duty for start_time whenever the track starts or
// changes direction. With no encoders it can't tell if the track really moved.
class TrackMotorDriver
{
public:
  TrackMotorDriver() = default;
  explicit TrackMotorDriver(const MotorCalibration & c)
  : calibration_(c) {}

  const MotorCalibration & calibration() const {return calibration_;}
  void reset() {direction_ = 0;}

  // Call once per control cycle; dt is the cycle time in s.
  MotorOutput step(double velocity, double dt)
  {
    auto out = velocity_to_motor_output(calibration_, velocity);
    if (out.direction != direction_) {
      direction_ = out.direction;
      push_left_ = calibration_.start_time;
    }
    if (out.direction != 0 && push_left_ > 1e-9) {
      out.duty = std::max(out.duty, std::clamp(calibration_.start_duty, 0.0, 1.0));
      push_left_ -= std::max(dt, 0.0);
    }
    return out;
  }

private:
  MotorCalibration calibration_;
  int direction_ = 0;
  double push_left_ = 0.0;
};

}  // namespace rasptank_hardware
