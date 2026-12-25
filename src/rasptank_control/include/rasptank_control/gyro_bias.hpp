// Learns the gyro's offset at rest. No ROS, so it can be unit tested.
//
// It learns only when the tracks are stopped AND the readings are steady, so lifting, pushing or
// turning the robot by hand, or its roll-out after a stop, is not mistaken for an offset.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <optional>

namespace rasptank_control
{

using Vec3 = std::array<double, 3>;

struct GyroBiasLimits
{
  double window = 1.0;        // s of steady readings needed
  double gyro_range = 0.008;  // rad/s, largest minus smallest within the window, on any axis
  double accel_range = 0.15;  // m/s^2, the same
  double max_change = 0.02;   // rad/s. A steady reading further off than this may be a slow turn...
  double accept_after = 10.0;  // s ...unless it lasts this long
  double time_constant = 2.0;  // s, for following slow changes
  double max_gap = 0.2;       // s without readings before starting again
};

class GyroBias
{
public:
  explicit GyroBias(const GyroBiasLimits & limits = {})
  : limits_(limits) {}

  // One reading, t in seconds. Returns the corrected turn rate, or nothing before the first
  // calibration. At rest the result is exactly zero.
  std::optional<Vec3> step(double t, bool tracks_stopped, const Vec3 & gyro, const Vec3 & accel)
  {
    if (!tracks_stopped || (!window_.empty() &&
      (t <= window_.back().t || t - window_.back().t > limits_.max_gap)))
    {
      window_.clear();
      far_since_.reset();
    }
    at_rest_ = false;
    if (tracks_stopped) {
      window_.push_back({t, gyro, accel});
      // Keep the shortest stretch that covers the window
      while (window_.size() > 2 && t - window_[1].t >= limits_.window) {
        window_.pop_front();
      }
      if (t - window_.front().t >= limits_.window && steady()) {
        learn(t);
      } else {
        far_since_.reset();
      }
    }
    if (!bias_) {
      return std::nullopt;
    }
    if (at_rest_) {
      return Vec3{0.0, 0.0, 0.0};
    }
    return Vec3{gyro[0] - (*bias_)[0], gyro[1] - (*bias_)[1], gyro[2] - (*bias_)[2]};
  }

  const std::optional<Vec3> & bias() const {return bias_;}
  bool at_rest() const {return at_rest_;}

private:
  struct Reading {double t; Vec3 gyro; Vec3 accel;};

  bool steady() const
  {
    for (int axis = 0; axis < 3; ++axis) {
      const auto range = [&](auto member) {
          const auto [low, high] = std::minmax_element(
            window_.begin(), window_.end(), [&](const Reading & a, const Reading & b) {
              return (a.*member)[axis] < (b.*member)[axis];
            });
          return ((*high).*member)[axis] - ((*low).*member)[axis];
        };
      if (range(&Reading::gyro) > limits_.gyro_range || range(&Reading::accel) > limits_.accel_range) {
        return false;
      }
    }
    return true;
  }

  void learn(double t)
  {
    // Only the older half: a movement that is just starting can still be within the limits.
    const std::size_t n = std::max<std::size_t>(1, window_.size() / 2);
    Vec3 mean{};
    for (std::size_t i = 0; i < n; ++i) {
      for (int axis = 0; axis < 3; ++axis) {mean[axis] += window_[i].gyro[axis] / n;}
    }
    if (bias_) {
      double change = 0.0;
      for (int axis = 0; axis < 3; ++axis) {
        change = std::max(change, std::abs(mean[axis] - (*bias_)[axis]));
      }
      if (change > limits_.max_change) {
        far_since_ = far_since_.value_or(t);
        if (t - *far_since_ < limits_.accept_after) {
          return;
        }
        bias_ = mean;
      }
      const double dt = t - window_[window_.size() - 2].t;
      const double share = std::min(1.0, dt / limits_.time_constant);
      for (int axis = 0; axis < 3; ++axis) {(*bias_)[axis] += share * (mean[axis] - (*bias_)[axis]);}
    } else {
      bias_ = mean;
    }
    far_since_.reset();
    at_rest_ = true;
  }

  GyroBiasLimits limits_;
  std::deque<Reading> window_;
  std::optional<Vec3> bias_;
  std::optional<double> far_since_;
  bool at_rest_ = false;
};

}  // namespace rasptank_control
