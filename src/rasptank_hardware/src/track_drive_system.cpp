#include "rasptank_hardware/track_drive_system.hpp"

#include <exception>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rasptank_hardware/params.hpp"
#include "rasptank_hardware/track_params.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rasptank_hardware
{

using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;
using CallbackReturn = hardware_interface::SystemInterface::CallbackReturn;

CallbackReturn TrackDriveSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    const auto & hw = info_.hardware_parameters;
    mock_ = param_bool(hw, "mock_hardware", false);
    gpio_chip_number_ = param_int(hw, "gpio_chip", 0);
    pwm_frequency_ = param_double(hw, "pwm_frequency", 1000.0);

    tracks_.clear();
    for (const auto & joint : info_.joints) {
      if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != HW_IF_VELOCITY)
      {
        RCLCPP_FATAL(
          get_logger(), "joint '%s' needs exactly one '%s' command interface",
          joint.name.c_str(), HW_IF_VELOCITY);
        return CallbackReturn::ERROR;
      }
      Track t;
      t.joint = joint.name;
      t.pin_a = param_int(joint.parameters, "pin_a");
      t.pin_b = param_int(joint.parameters, "pin_b");
      t.pin_enable = param_int(joint.parameters, "pin_enable");
      t.driver = TrackMotorDriver(motor_calibration(joint.parameters));
      tracks_.push_back(t);
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "invalid configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }

  if (tracks_.empty()) {
    RCLCPP_FATAL(get_logger(), "no track joints configured");
    return CallbackReturn::ERROR;
  }
  if (!mock_ && !GpioChip::available()) {
    RCLCPP_FATAL(
      get_logger(), "real hardware requested but built without lgpio "
      "(install liblgpio-dev and rebuild, or set use_mock_hardware:=true)");
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    get_logger(), "%zu tracks, %s", tracks_.size(), mock_ ? "MOCK hardware" : "L298 via lgpio");
  for (const auto & t : tracks_) {
    const auto & c = t.driver.calibration();
    RCLCPP_INFO(
      get_logger(), "%s: %.1f to %.1f rad/s, min duty %.2f, lowest %.2f, start %.2f for %.2f s",
      t.joint.c_str(), slowest_velocity(c), c.max_velocity, c.min_duty, c.lowest_duty, c.start_duty, c.start_time);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_configure(const rclcpp_lifecycle::State &)
{
  for (auto & t : tracks_) {
    t.command = t.position = t.velocity = 0.0;
    t.output_valid = false;
  }
  if (mock_) {
    return CallbackReturn::SUCCESS;
  }
  try {
    gpio_.open(gpio_chip_number_);
    for (const auto & t : tracks_) {
      gpio_.claim_output(t.pin_a);
      gpio_.claim_output(t.pin_b);
      gpio_.claim_output(t.pin_enable);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "GPIO setup failed: %s", e.what());
    gpio_.close();
    return CallbackReturn::ERROR;
  }
  stop_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_all();
  gpio_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (auto & t : tracks_) {
    t.command = 0.0;
  }
  stop_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  stop_all();
  gpio_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TrackDriveSystem::on_error(const rclcpp_lifecycle::State &)
{
  stop_all();
  gpio_.close();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> TrackDriveSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & t : tracks_) {
    out.emplace_back(t.joint, HW_IF_POSITION, &t.position);
    out.emplace_back(t.joint, HW_IF_VELOCITY, &t.velocity);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> TrackDriveSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (auto & t : tracks_) {
    out.emplace_back(t.joint, HW_IF_VELOCITY, &t.command);
  }
  return out;
}

return_type TrackDriveSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  // No encoders: integrate the velocity that the applied duty should give.
  for (auto & t : tracks_) {
    t.position += t.velocity * period.seconds();
  }
  return return_type::OK;
}

return_type TrackDriveSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  try {
    for (auto & t : tracks_) {
      apply(t, t.driver.step(t.command, period.seconds()));
      t.velocity = achieved_velocity(t.driver.calibration(), t.command);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "motor write failed: %s", e.what());
    return return_type::ERROR;
  }
  return return_type::OK;
}

void TrackDriveSystem::apply(Track & t, const MotorOutput & out)
{
  if (t.output_valid && out == t.applied) {
    return;  // re-sending software PWM restarts its cycle; only write on change
  }
  if (!mock_ && gpio_.is_open()) {
    // Same direction: only change the duty. Stopping the PWM as well makes the power uneven.
    if (!t.output_valid || out.direction != t.applied.direction || out.direction == 0) {
      // Drop enable first so direction changes never shoot through at full duty.
      gpio_.pwm(t.pin_enable, pwm_frequency_, 0.0);
      gpio_.write(t.pin_a, out.direction > 0 ? 1 : 0);
      gpio_.write(t.pin_b, out.direction < 0 ? 1 : 0);
    }
    if (out.direction != 0) {
      gpio_.pwm(t.pin_enable, pwm_frequency_, out.duty);
    }
  }
  RCLCPP_DEBUG(get_logger(), "%s: dir %d duty %.2f", t.joint.c_str(), out.direction, out.duty);
  t.applied = out;
  t.output_valid = true;
}

void TrackDriveSystem::stop_all()
{
  for (auto & t : tracks_) {
    t.velocity = 0.0;
    t.driver.reset();
    try {
      t.output_valid = false;
      apply(t, MotorOutput{});
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "failed to stop %s: %s", t.joint.c_str(), e.what());
      // Second way to stop: with both direction pins low the motor gets no power.
      for (int pin : {t.pin_a, t.pin_b}) {
        try {
          gpio_.write(pin, 0);
        } catch (const std::exception &) {
        }
      }
    }
  }
}

}  // namespace rasptank_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rasptank_hardware::TrackDriveSystem, hardware_interface::SystemInterface)
