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
  double speed_ratio = 1.2;     // real speed / commanded speed, until it has been measured
  double max_speed_ratio = 1.8;
};

class ObstacleLimiter
{
public:
  explicit ObstacleLimiter(const ObstacleLimits & limits = {})
  : limits_(limits), ratio_(limits.speed_ratio) {}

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
    learn_ratio(t, distance);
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
    const double out = limited(t, speed);
    commands_.push_back({t, out});
    while (commands_.front().t < t - STEADY) {commands_.pop_front();}
    return out;
  }

  bool blocked() const {return blocked_;}
  double speed_ratio() const {return ratio_;}

private:
  struct Reading {double t; double distance;};
  struct Command {double t; double speed;};
  static constexpr double STEADY = 1.0;  // s at one speed before the closing speed is compared with it
  static constexpr std::size_t FIT = 6;  // readings

  double limited(double t, double speed)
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

  // How much faster the robot really drives than commanded, from how quickly the distance shrinks. It depends on
  // the battery and the floor. Only while the command is steady and the distance shrinks evenly.
  void learn_ratio(double t, double distance)
  {
    if (!std::isfinite(distance)) {
      fit_.clear();
      return;
    }
    fit_.push_back({t, distance});
    if (fit_.size() > FIT) {fit_.pop_front();}
    if (fit_.size() < FIT || t - fit_.front().t > limits_.timeout * 2.0 || commands_.empty() ||
      t - commands_.front().t < 0.8 * STEADY)
    {
      return;
    }
    const auto slower = [](const Command & a, const Command & b) {return a.speed < b.speed;};
    const double least = std::min_element(commands_.begin(), commands_.end(), slower)->speed;
    const double most = std::max_element(commands_.begin(), commands_.end(), slower)->speed;
    if (least <= 0.0 || most > 1.02 * least) {
      return;
    }
    double mt = 0.0, md = 0.0, tt = 0.0, td = 0.0;
    for (const auto & r : fit_) {mt += r.t / FIT; md += r.distance / FIT;}
    for (const auto & r : fit_) {tt += (r.t - mt) * (r.t - mt); td += (r.t - mt) * (r.distance - md);}
    const double slope = td / tt;
    for (const auto & r : fit_) {
      if (std::abs(r.distance - md - slope * (r.t - mt)) > 0.03) {
        return;  // a jump, not driving
      }
    }
    ratio_ = std::clamp(-slope / most, 1.0, limits_.max_speed_ratio);
  }

  // The command v whose real speed needs exactly this room to stop: v * delay + v^2 / (2 * deceleration)
  double allowed(double room) const
  {
    if (room <= 0.0) {
      return 0.0;
    }
    const double a = limits_.deceleration, d = limits_.delay;
    return a * (std::sqrt(d * d + 2.0 * room / a) - d) / ratio_;
  }

  ObstacleLimits limits_;
  std::deque<Reading> readings_;
  std::deque<Reading> fit_;
  std::deque<Command> commands_;
  double ratio_;
  bool blocked_ = false;
};

}  // namespace rasptank_control
