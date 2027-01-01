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
  double min_approach = 0.05;   // m, the least distance that approach() can ask for
  double approach_stop = 0.18;  // m, while approaching: closer than this only in pushes
  double push_time = 0.15;      // s, the longest push while approaching
  double push_travel = 0.45;    // m that the robot moves for each second of a push, rolling out included
  double push_rest = 0.8;       // s without driving forwards before each push, to roll out and measure again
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

  // For the next half second, allow driving up to approach_stop, and short pushes from there to this distance.
  void approach(double t, double distance)
  {
    if (std::isfinite(distance)) {
      approach_ = std::max(distance, limits_.min_approach);
      approach_until_ = t + 0.5;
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
    double out = limited(t, speed);
    if (blocked_ && speed > 0.0 && out == 0.0 && fresh(t)) {
      out = push(t, speed);
    }
    if (out > 0.0) {last_forward_ = t;}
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

  // Too close to drive on. While approaching: one short push, a rest, the next push.
  double push(double t, double speed)
  {
    const double room = nearest() - approach_;
    if (t > approach_until_ || room <= 0.0) {
      return 0.0;
    }
    if (t - last_forward_ >= limits_.push_rest) {
      push_start_ = t;
      push_end_ = t + std::min(limits_.push_time, room / limits_.push_travel);
    }
    return t >= push_start_ && t < push_end_ ? speed : 0.0;
  }

  double limited(double t, double speed)
  {
    if (speed <= 0.0) {
      return speed;
    }
    if (!fresh(t)) {
      return 0.0;
    }
    // While approaching it may drive on a little further, still braking in time.
    const double stop = t > approach_until_ ? limits_.stop_distance :
      std::min(std::max(approach_, limits_.approach_stop), limits_.stop_distance);
    const double room = nearest() - stop;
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
  double approach_ = 0.0;
  double approach_until_ = -std::numeric_limits<double>::infinity();
  double last_forward_ = -std::numeric_limits<double>::infinity();
  double push_start_ = 0.0;
  double push_end_ = 0.0;
};

}  // namespace rasptank_control
