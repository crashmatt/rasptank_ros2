// Simulation only: turns the controller's sprocket velocities into belt speeds for Gazebo's
// TrackController, with the stiction and friction of each track in between.
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "rasptank_hardware/track_params.hpp"
#include "rasptank_sim/track_motor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

class TrackMotors : public rclcpp::Node
{
public:
  TrackMotors()
  : Node("track_motors")
  {
    ideal_ = declare_parameter("ideal", false);
    sprocket_radius_ = declare_parameter("sprocket_radius", 0.022);
    turn_load_ = declare_parameter("turn_load", 0.0);
    for (const std::string side : {"left", "right"}) {
      rasptank_sim::TrackFriction f;
      f.static_duty = declare_parameter(side + ".static_duty", 0.0);
      f.kinetic_duty = declare_parameter(side + ".kinetic_duty", 0.0);
      f.time_constant = declare_parameter(side + ".time_constant", 0.05);
      f.stall_duty = declare_parameter(side + ".stall_duty", 0.0);
      f.max_velocity = declare_parameter(side + ".max_velocity", 0.0);
      tracks_.push_back(
        {side + "_track_joint", f, std::nullopt,
          create_publisher<std_msgs::msg::Float64>("sim/" + side + "_belt_speed", 10)});
    }
    // The driver settings come from the robot model, so this runs what the robot would run.
    model_sub_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {on_model(msg.data);});
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);});
  }

private:
  struct Track
  {
    std::string joint;
    rasptank_sim::TrackFriction friction;
    std::optional<rasptank_sim::TrackMotor> motor;  // set once the robot model arrives
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub;
  };

  void on_model(const std::string & urdf)
  {
    for (const auto & hw : hardware_interface::parse_control_resources_from_urdf(urdf)) {
      for (const auto & joint : hw.joints) {
        for (auto & t : tracks_) {
          if (t.joint == joint.name) {
            auto c = rasptank_hardware::motor_calibration(joint.parameters);
            c.reversed = false;  // motor wiring, not motion
            t.motor.emplace(c, t.friction);
            RCLCPP_INFO(
              get_logger(), "%s: driver min %.2f start %.2f for %.2f s, friction %.2f / %.2f",
              t.joint.c_str(), c.min_duty, c.start_duty, c.start_time,
              t.friction.kinetic_duty, t.friction.static_duty);
          }
        }
      }
    }
  }

  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    const double dt = last_ ? (stamp - *last_).seconds() : 0.0;
    last_ = stamp;
    if (dt <= 0.0) {
      return;
    }
    // 0 when driving straight, 1 when turning on the spot or on one track.
    double difference = 0.0, total = 0.0;
    for (std::size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
      if (msg.name[i] == tracks_[0].joint || msg.name[i] == tracks_[1].joint) {
        difference += msg.name[i] == tracks_[0].joint ? msg.velocity[i] : -msg.velocity[i];
        total += std::abs(msg.velocity[i]);
      }
    }
    const double turning = total > 0.1 ? std::abs(difference) / total : 0.0;
    for (auto & t : tracks_) {
      if (!t.motor) {
        continue;
      }
      for (std::size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
        if (msg.name[i] == t.joint && std::isfinite(msg.velocity[i])) {
          std_msgs::msg::Float64 out;
          out.data = sprocket_radius_ *
            (ideal_ ? msg.velocity[i] : t.motor->step(msg.velocity[i], dt, turning * turn_load_));
          t.pub->publish(out);
        }
      }
    }
  }

  bool ideal_ = false;
  double sprocket_radius_ = 0.0;
  double turn_load_ = 0.0;
  std::vector<Track> tracks_;
  std::optional<rclcpp::Time> last_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr model_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackMotors>());
  rclcpp::shutdown();
}
