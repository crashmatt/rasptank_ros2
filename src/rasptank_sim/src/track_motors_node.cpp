// Simulation only: turns the controller's sprocket velocities into belt speeds for Gazebo's
// TrackController, with the stiction and friction of each track in between.
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "rasptank_sim/track_motor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

class TrackMotors : public rclcpp::Node
{
public:
  TrackMotors()
  : Node("track_motors")
  {
    ideal_ = declare_parameter("ideal", false);
    sprocket_radius_ = declare_parameter("sprocket_radius", 0.022);
    rasptank_hardware::MotorCalibration driver;
    driver.max_velocity = declare_parameter("driver.max_wheel_velocity", 10.0);
    driver.min_duty = declare_parameter("driver.min_duty", 0.2);
    driver.zero_threshold = declare_parameter("driver.zero_threshold", 0.02);
    for (const std::string side : {"left", "right"}) {
      rasptank_sim::TrackFriction f;
      f.static_duty = declare_parameter(side + ".static_duty", 0.0);
      f.kinetic_duty = declare_parameter(side + ".kinetic_duty", 0.0);
      f.time_constant = declare_parameter(side + ".time_constant", 0.05);
      tracks_.push_back(
        {side + "_track_joint", rasptank_sim::TrackMotor(driver, f),
          create_publisher<std_msgs::msg::Float64>("sim/" + side + "_belt_speed", 10)});
    }
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);});
  }

private:
  struct Track
  {
    std::string joint;
    rasptank_sim::TrackMotor motor;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub;
  };

  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    const double dt = last_ ? (stamp - *last_).seconds() : 0.0;
    last_ = stamp;
    if (dt <= 0.0) {
      return;
    }
    for (auto & t : tracks_) {
      for (std::size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
        if (msg.name[i] == t.joint && std::isfinite(msg.velocity[i])) {
          std_msgs::msg::Float64 out;
          out.data = sprocket_radius_ *
            (ideal_ ? msg.velocity[i] : t.motor.step(msg.velocity[i], dt));
          t.pub->publish(out);
        }
      }
    }
  }

  bool ideal_ = false;
  double sprocket_radius_ = 0.0;
  std::vector<Track> tracks_;
  std::optional<rclcpp::Time> last_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackMotors>());
  rclcpp::shutdown();
}
