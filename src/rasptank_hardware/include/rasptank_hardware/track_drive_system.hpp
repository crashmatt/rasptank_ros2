// ros2_control system for the two RaspTank Pro track motors on the L298 H-bridge.
//
// Each joint: command "velocity" (sprocket rad/s), states "position" and "velocity".
// There are no encoders, so state is the open-loop estimate of what was commanded.
#pragma once

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rasptank_hardware/gpio_chip.hpp"
#include "rasptank_hardware/mapping.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rasptank_hardware
{

class TrackDriveSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(TrackDriveSystem)

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Track
  {
    std::string joint;
    int pin_a = -1;
    int pin_b = -1;
    int pin_enable = -1;
    MotorCalibration calibration;
    double command = 0.0;
    double position = 0.0;
    double velocity = 0.0;
    MotorOutput applied;
    bool output_valid = false;  // force first write
  };

  void apply(Track & track, const MotorOutput & out);
  void stop_all();

  bool mock_ = true;
  int gpio_chip_number_ = 0;
  double pwm_frequency_ = 1000.0;
  GpioChip gpio_;
  std::vector<Track> tracks_;
};

}  // namespace rasptank_hardware
