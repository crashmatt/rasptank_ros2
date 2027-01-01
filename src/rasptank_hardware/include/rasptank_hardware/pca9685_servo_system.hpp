// ros2_control system for the RaspTank Pro arm and camera-tilt servos on the PCA9685.
//
// Each joint: command "position" (rad), state "position" (rad, = last applied command;
// hobby servos give no feedback). After activation the servos are switched on one by one, in the
// order the joints are listed, "start_interval" seconds apart. Each starts where it was last: where it
// still holds, or else as saved in "state_file", as the arm stays put without power. Without either
// it jumps to its reset angle. A joint with "limp_start_deg" goes there instead if it is limp: the
// gripper opens, as dropping something is better than squashing it.
#pragma once

#include <future>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rasptank_hardware/mapping.hpp"
#include "rasptank_hardware/pca9685.hpp"
#include "rasptank_hardware/servo_memory.hpp"
#include "rasptank_hardware/servo_start.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rasptank_hardware
{

class Pca9685ServoSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Pca9685ServoSystem)

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Servo
  {
    std::string joint;
    int channel = -1;
    ServoCalibration calibration;
    double reset_rad = 0.0;
    std::optional<double> limp_start_deg;  // where to start if it doesn't hold
    double start_us = -1.0;  // where it was last, or -1 if that isn't known
    double command = 0.0;
    double position = 0.0;
    double applied_us = -1.0;
  };

  void apply(Servo & servo, double angle_rad);
  void release_outputs();
  void find_last_positions();
  void remember(double now, bool wait);

  bool mock_ = true;
  bool release_on_shutdown_ = false;
  std::string i2c_device_ = "/dev/i2c-1";
  int i2c_address_ = 0x40;
  double pwm_frequency_ = 50.0;
  double start_interval_ = 0.5;
  std::string state_file_;  // empty: don't remember
  ServoPulses saved_;
  double last_save_ = 0.0;
  std::future<bool> saving_;
  ServoStarter starter_;
  Pca9685 pca_;
  std::vector<Servo> servos_;
};

}  // namespace rasptank_hardware
