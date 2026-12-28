// Limits the forward speed so that the robot stops before an obstacle. No ROS, so it can be unit tested.
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace rasptank_control
{

struct ObstacleLimits
{
  double stop_distance = 0.25;  // m left in front of the sensor after rolling to a stop
  double deceleration = 0.4;    // m/s^2 while rolling to a stop
  double delay = 0.3;           // s from an echo until the tracks react
  double min_speed = 0.2;       // m/s, the tracks can't go slower: below this, stop
  double release = 0.05;        // m further away before driving on, so that it doesn't stutter
  int readings = 3;             // use the nearest of this many readings
  double timeout = 0.5;         // s without readings before forward driving is stopped
};

class ObstacleLimiter
{
public:
  explicit ObstacleLimiter(const ObstacleLimits & limits = {})
  : limits_(limits) {}

  // Distance in m, +inf when nothing is in range, -inf when too close to measure. t in seconds.
  void reading(double t, double distance)
  {
    if (std::isnan(distance)) {
      return;  // as if no reading came
    }
    readings_.push_back({t, distance});
    while (static_cast<int>(readings_.size()) > std::max(1, limits_.readings)) {
      readings_.pop_front();
    }
  }

  bool fresh(double t) const
  {
    return !readings_.empty() && t - readings_.back().t <= limits_.timeout;
  }

  double nearest() const
  {
    double d = std::numeric_limits<double>::infinity();
    for (const auto & r : readings_) {d = std::min(d, r.distance);}
    return d;
  }

  // Returns the forward speed to use. Reversing is never limited: the sensor only looks ahead.
  double limit(double t, double speed)
  {
    if (speed <= 0.0) {
      return speed;
    }
    if (!fresh(t)) {
      return 0.0;
    }
    const double room = nearest() - limits_.stop_distance;
    if (allowed(room) < limits_.min_speed) {
      blocked_ = true;
    } else if (allowed(room - limits_.release) >= limits_.min_speed) {
      blocked_ = false;
    }
    return blocked_ ? 0.0 : std::min(speed, allowed(room));
  }

  bool blocked() const {return blocked_;}

private:
  struct Reading {double t; double distance;};

  // The speed v that needs exactly this room to stop: v * delay + v^2 / (2 * deceleration)
  double allowed(double room) const
  {
    if (room <= 0.0) {
      return 0.0;
    }
    const double a = limits_.deceleration, d = limits_.delay;
    return a * (std::sqrt(d * d + 2.0 * room / a) - d);
  }

  ObstacleLimits limits_;
  std::deque<Reading> readings_;
  bool blocked_ = false;
};

}  // namespace rasptank_control
