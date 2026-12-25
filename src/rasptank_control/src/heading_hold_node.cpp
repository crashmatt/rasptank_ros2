// Makes the robot turn at the commanded rate, and drive straight when told to, using the gyro.
//
//   cmd_vel -> this node -> diff_drive_controller/cmd_vel
//
// Corrected commands keep the time stamp of the original, so the drive controller's cmd_vel_timeout
// still counts from the last command somebody really sent. Without fresh IMU data, commands pass
// through unchanged.
//
// If the robot is told to turn but the gyro sees no turn, the tracks are stopped until the command
// ends (a stop, or no commands for command_timeout). drive/stuck is then true until the next drive.
#include <optional>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rasptank_control/heading_controller.hpp"
#include "rasptank_control/stuck_detector.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Imu;

class HeadingHold : public rclcpp::Node
{
public:
  HeadingHold()
  : Node("heading_hold")
  {
    rasptank_control::HeadingGains g;
    g.kp = declare_parameter("kp", g.kp);
    g.ki = declare_parameter("ki", g.ki);
    g.max_correction = declare_parameter("max_correction", g.max_correction);
    g.max_acceleration = declare_parameter("max_acceleration", g.max_acceleration);
    controller_ = rasptank_control::HeadingController(g);
    rasptank_control::StuckLimits l;
    l.min_command = declare_parameter("stuck_min_command", l.min_command);
    l.min_rate = declare_parameter("stuck_min_rate", l.min_rate);
    l.time = declare_parameter("stuck_time", l.time);
    detector_ = rasptank_control::StuckDetector(l);
    command_timeout_ = declare_parameter("command_timeout", 0.5);
    imu_timeout_ = declare_parameter("imu_timeout", 0.2);

    pub_ = create_publisher<TwistStamped>("cmd_vel_out", rclcpp::SystemDefaultsQoS());
    stuck_pub_ = create_publisher<std_msgs::msg::Bool>(
      "drive/stuck", rclcpp::QoS(1).transient_local());
    warn(false);
    cmd_sub_ = create_subscription<TwistStamped>(
      "cmd_vel", rclcpp::SystemDefaultsQoS(), [this](const TwistStamped & m) {on_command(m);});
    imu_sub_ = create_subscription<Imu>(
      "imu", rclcpp::SensorDataQoS(), [this](const Imu & m) {on_imu(m);});
  }

private:
  static bool is_stop(const TwistStamped & m)
  {
    return m.twist.linear.x == 0.0 && m.twist.angular.z == 0.0;
  }

  void warn(bool stuck)
  {
    warning_ = stuck;
    std_msgs::msg::Bool m;
    m.data = stuck;
    stuck_pub_->publish(m);
  }

  // The command ended. The warning stays, so that it can be seen.
  void end_drive()
  {
    controller_.reset();
    detector_.reset();
  }

  void on_command(const TwistStamped & msg)
  {
    command_ = msg;
    if (rclcpp::Time(msg.header.stamp).nanoseconds() == 0) {
      command_->header.stamp = now();  // "no stamp" means now, as in the drive controller
    }
    const bool imu_ok = last_imu_ && (now() - *last_imu_).seconds() < imu_timeout_;
    if (is_stop(msg)) {
      end_drive();
      pub_->publish(*command_);
    } else if (detector_.stuck()) {
      command_->twist = geometry_msgs::msg::Twist();
      pub_->publish(*command_);
      command_->twist = msg.twist;
    } else if (!imu_ok) {
      end_drive();
      pub_->publish(*command_);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no recent IMU data: driving without correction");
    }  // otherwise the next IMU message, within 20 ms, sends it
  }

  void on_imu(const Imu & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    const double dt = last_imu_ ? (stamp - *last_imu_).seconds() : 0.0;
    last_imu_ = stamp;

    if (!command_ || is_stop(*command_)) {
      return;
    }
    if ((now() - command_->header.stamp).seconds() > command_timeout_) {
      end_drive();  // the drive controller stops the robot by itself
      command_.reset();
      return;
    }
    if (dt <= 0.0 || dt > imu_timeout_) {
      return;
    }
    const auto & q = msg.orientation;
    const auto & w = msg.angular_velocity;
    const double rate = rasptank_control::vertical_rate(q.x, q.y, q.z, q.w, w.x, w.y, w.z);
    auto out = *command_;
    const bool was_stuck = detector_.stuck();
    if (detector_.step(command_->twist.angular.z, rate, dt)) {
      if (!was_stuck) {
        RCLCPP_ERROR(
          get_logger(), "told to turn, but the robot doesn't: tracks stopped until the command ends");
        warn(true);
      }
      out.twist = geometry_msgs::msg::Twist();
      pub_->publish(out);
      return;
    }
    if (warning_) {
      warn(false);  // a new drive
    }
    out.twist.angular.z = controller_.step(command_->twist.angular.z, rate, dt);
    pub_->publish(out);

    saturated_for_ = controller_.saturated() ? saturated_for_ + dt : 0.0;
    if (saturated_for_ > 1.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "correction at its limit: a track is stuck, or left and right are swapped");
    }
  }

  rasptank_control::HeadingController controller_;
  rasptank_control::StuckDetector detector_;
  bool warning_ = false;
  double command_timeout_ = 0.5;
  double imu_timeout_ = 0.2;
  double saturated_for_ = 0.0;
  std::optional<TwistStamped> command_;
  std::optional<rclcpp::Time> last_imu_;
  rclcpp::Publisher<TwistStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stuck_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HeadingHold>());
  rclcpp::shutdown();
}
