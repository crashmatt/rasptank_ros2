// Yaw-rate and heading correction from the gyro. No ROS, so it can be unit tested.
#pragma once

#include <algorithm>
#include <cmath>

namespace rasptank_control
{

struct HeadingGains
{
  double kp = 0.4;              // rad/s of correction per rad/s of turn-rate error
  double ki = 2.0;              // rad/s of correction per rad of heading error
  double max_correction = 0.8;  // rad/s
  double max_acceleration = 4.0;  // rad/s^2, the drive controller's own limit on turning
};

class HeadingController
{
public:
  explicit HeadingController(const HeadingGains & gains = {})
  : gains_(gains) {}

  // Forget the heading. Call whenever the robot is told to stop.
  void reset() {reference_ = heading_error_ = correction_ = 0.0;}

  // commanded, measured: turn rate in rad/s, positive left. Returns the turn rate to send.
  double step(double commanded, double measured, double dt)
  {
    // Expect the robot to speed up no faster than the drive controller lets it.
    const double change = gains_.max_acceleration * dt;
    reference_ += std::clamp(commanded - reference_, -change, change);

    const double rate_error = reference_ - measured;
    heading_error_ += rate_error * dt;
    if (gains_.ki > 0.0) {  // don't store more error than the correction can use
      const double limit = gains_.max_correction / gains_.ki;
      heading_error_ = std::clamp(heading_error_, -limit, limit);
    }
    correction_ = std::clamp(
      gains_.kp * rate_error + gains_.ki * heading_error_,
      -gains_.max_correction, gains_.max_correction);
    return commanded + correction_;
  }

  bool saturated() const
  {
    return std::abs(correction_) >= gains_.max_correction * 0.999;
  }

private:
  HeadingGains gains_;
  double reference_ = 0.0;
  double heading_error_ = 0.0;
  double correction_ = 0.0;
};

// Rotation rate about true vertical, for any IMU mounting angle. q is the IMU's orientation in a
// frame with z up, w its angular velocity in its own frame.
inline double vertical_rate(
  double qx, double qy, double qz, double qw, double wx, double wy, double wz)
{
  return 2.0 * (qx * qz - qw * qy) * wx + 2.0 * (qy * qz + qw * qx) * wy +
         (1.0 - 2.0 * (qx * qx + qy * qy)) * wz;
}

}  // namespace rasptank_control
