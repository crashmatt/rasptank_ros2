// Slows the robot down and stops it before an obstacle seen by the ultrasonic rangefinder.
//
//   cmd_vel -> this node -> cmd_vel_out
//
// A program that picks things up may come closer: while it keeps sending a shorter distance on
// drive/approach, it may drive up to approach_stop, and short pushes are allowed from there on.
//
// Only driving forwards is limited; reversing and turning pass through. Without recent readings the
// robot doesn't drive forwards. Commands keep their time stamp, so the drive controller's timeout
// still counts from the last command somebody really sent.
#include <optional>
#include <stdexcept>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rasptank_control/obstacle_limiter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Range;

class ObstacleStop : public rclcpp::Node
{
public:
  ObstacleStop()
  : Node("obstacle_stop")
  {
    rasptank_control::ObstacleLimits l;
    l.stop_distance = declare_parameter("stop_distance", l.stop_distance);
    l.deceleration = declare_parameter("deceleration", l.deceleration);
    l.delay = declare_parameter("delay", l.delay);
    l.min_speed = declare_parameter("min_speed", l.min_speed);
    l.release = declare_parameter("release", l.release);
    l.readings = declare_parameter("readings", l.readings);
    l.timeout = declare_parameter("range_timeout", l.timeout);
    if (!(l.deceleration > 0.0)) {
      throw std::invalid_argument("deceleration must be above 0");
    }
    l.speed_ratio = declare_parameter("speed_ratio", l.speed_ratio);
    l.min_approach = declare_parameter("min_approach", l.min_approach);
    l.approach_stop = declare_parameter("approach_stop", l.approach_stop);
    l.push_time = declare_parameter("push_time", l.push_time);
    l.push_travel = declare_parameter("push_travel", l.push_travel);
    if (!(l.push_travel > 0.0)) {
      throw std::invalid_argument("push_travel must be above 0");
    }
    l.push_rest = declare_parameter("push_rest", l.push_rest);
    limiter_ = rasptank_control::ObstacleLimiter(l);
    command_timeout_ = declare_parameter("command_timeout", 0.5);

    pub_ = create_publisher<TwistStamped>("cmd_vel_out", rclcpp::SystemDefaultsQoS());
    obstacle_pub_ = create_publisher<std_msgs::msg::Bool>(
      "drive/obstacle", rclcpp::QoS(1).transient_local());
    report(false);
    cmd_sub_ = create_subscription<TwistStamped>(
      "cmd_vel", rclcpp::SystemDefaultsQoS(), [this](const TwistStamped & m) {
        command_ = m;
        if (rclcpp::Time(m.header.stamp).nanoseconds() == 0) {
          command_->header.stamp = now();  // "no stamp" means now, as in the drive controller
        }
        send();
      });
    range_sub_ = create_subscription<Range>(
      "range", rclcpp::SensorDataQoS(), [this](const Range & m) {
        limiter_.reading(now().seconds(), m.range);
        send_if_forward();
      });
    approach_sub_ = create_subscription<std_msgs::msg::Float32>(
      "drive/approach", rclcpp::QoS(1), [this](const std_msgs::msg::Float32 & m) {
        limiter_.approach(now().seconds(), m.data);
      });
    // Also when the readings stop coming
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.1), [this] {
        if (!limiter_.fresh(now().seconds())) {
          send_if_forward();
        }
      });
  }

private:
  // The last command still counts, but the obstacle may have come closer.
  void send_if_forward()
  {
    if (command_ && command_->twist.linear.x > 0.0 &&
      (now() - command_->header.stamp).seconds() <= command_timeout_)
    {
      send();
    }
  }

  void send()
  {
    const double t = now().seconds();
    const double asked = command_->twist.linear.x;
    auto out = *command_;
    out.twist.linear.x = limiter_.limit(t, asked);
    pub_->publish(out);

    const bool stopped = asked > 0.0 && out.twist.linear.x == 0.0;
    if (stopped && !limiter_.fresh(t)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no distance readings: not driving forwards");
    } else if (stopped && !obstacle_) {
      RCLCPP_INFO(get_logger(), "obstacle at %.2f m: stopping. Real speed is %.2f times the command",
        limiter_.nearest(), limiter_.speed_ratio());
    }
    if (stopped != obstacle_) {
      report(stopped);
    }
  }

  void report(bool obstacle)
  {
    obstacle_ = obstacle;
    std_msgs::msg::Bool m;
    m.data = obstacle;
    obstacle_pub_->publish(m);
  }

  rasptank_control::ObstacleLimiter limiter_;
  bool obstacle_ = false;
  double command_timeout_ = 0.5;
  std::optional<TwistStamped> command_;
  rclcpp::Publisher<TwistStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<Range>::SharedPtr range_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr approach_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleStop>());
  rclcpp::shutdown();
}
