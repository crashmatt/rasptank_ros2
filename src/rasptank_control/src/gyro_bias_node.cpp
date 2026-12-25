// Removes the gyro's offset, which it learns while the robot is at rest:
//
//   imu (raw) + odom -> this node -> imu_unbiased, bias
//
// Nothing is published on imu_unbiased until the first calibration.
#include <cmath>
#include <optional>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rasptank_control/gyro_bias.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using sensor_msgs::msg::Imu;

class GyroBiasNode : public rclcpp::Node
{
public:
  GyroBiasNode()
  : Node("gyro_bias")
  {
    rasptank_control::GyroBiasLimits l;
    l.window = declare_parameter("window", l.window);
    l.gyro_range = declare_parameter("gyro_range", l.gyro_range);
    l.accel_range = declare_parameter("accel_range", l.accel_range);
    l.max_change = declare_parameter("max_change", l.max_change);
    l.accept_after = declare_parameter("accept_after", l.accept_after);
    l.time_constant = declare_parameter("time_constant", l.time_constant);
    estimator_ = rasptank_control::GyroBias(l);
    odom_threshold_ = declare_parameter("odom_threshold", 0.001);
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);

    pub_ = create_publisher<Imu>("imu_unbiased", rclcpp::SensorDataQoS().reliable());
    bias_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("bias", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & m) {
        stopped_ = std::abs(m.twist.twist.linear.x) < odom_threshold_ &&
        std::abs(m.twist.twist.angular.z) < odom_threshold_;
        last_odom_ = now();
      });
    imu_sub_ = create_subscription<Imu>(
      "imu", rclcpp::SensorDataQoS(), [this](const Imu & m) {on_imu(m);});
  }

private:
  void on_imu(const Imu & msg)
  {
    const auto & w = msg.angular_velocity;
    const auto & a = msg.linear_acceleration;
    const bool stopped =
      stopped_ && last_odom_ && (now() - *last_odom_).seconds() < odom_timeout_;
    const bool first = !estimator_.bias();
    const auto rate = estimator_.step(
      rclcpp::Time(msg.header.stamp).seconds(), stopped, {w.x, w.y, w.z}, {a.x, a.y, a.z});
    if (!rate) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "waiting for the robot to stand still to calibrate the gyro");
      return;
    }
    const auto & b = *estimator_.bias();
    if (first) {
      RCLCPP_INFO(get_logger(), "gyro calibrated: offset %.4f %.4f %.4f rad/s", b[0], b[1], b[2]);
    }
    auto out = msg;
    out.angular_velocity.x = (*rate)[0];
    out.angular_velocity.y = (*rate)[1];
    out.angular_velocity.z = (*rate)[2];
    pub_->publish(out);
    geometry_msgs::msg::Vector3Stamped bias;
    bias.header = msg.header;
    bias.vector.x = b[0];
    bias.vector.y = b[1];
    bias.vector.z = b[2];
    bias_pub_->publish(bias);
  }

  rasptank_control::GyroBias estimator_;
  double odom_threshold_ = 0.0;
  double odom_timeout_ = 0.0;
  bool stopped_ = false;
  std::optional<rclcpp::Time> last_odom_;
  rclcpp::Publisher<Imu>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr bias_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GyroBiasNode>());
  rclcpp::shutdown();
}
