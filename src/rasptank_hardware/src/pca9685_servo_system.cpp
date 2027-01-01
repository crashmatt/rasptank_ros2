#include "rasptank_hardware/pca9685_servo_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rasptank_hardware/params.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rasptank_hardware
{

using hardware_interface::HW_IF_POSITION;
using hardware_interface::return_type;
using CallbackReturn = hardware_interface::SystemInterface::CallbackReturn;

namespace
{
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr double DEG_TO_RAD = M_PI / 180.0;

double steady_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

CallbackReturn Pca9685ServoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    const auto & hw = info_.hardware_parameters;
    mock_ = param_bool(hw, "mock_hardware", false);
    release_on_shutdown_ = param_bool(hw, "release_on_shutdown", false);
    i2c_device_ = param_str(hw, "i2c_device", "/dev/i2c-1");
    i2c_address_ = param_int(hw, "i2c_address", 0x40);
    pwm_frequency_ = param_double(hw, "pwm_frequency", 50.0);
    start_interval_ = param_double(hw, "start_interval", 0.5);
    if (!(start_interval_ >= 0.0 && start_interval_ <= 5.0)) {
      throw std::invalid_argument("start_interval must be 0..5 s");
    }

    // Mock servos don't remember, unless the environment says where.
    const char * file = std::getenv("RASPTANK_SERVO_FILE");
    state_file_ = expand_home(file ? file : mock_ ? "" : param_str(hw, "state_file", ""));

    servos_.clear();
    for (const auto & joint : info_.joints) {
      if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != HW_IF_POSITION)
      {
        RCLCPP_FATAL(
          get_logger(), "joint '%s' needs exactly one '%s' command interface",
          joint.name.c_str(), HW_IF_POSITION);
        return CallbackReturn::ERROR;
      }
      const auto & p = joint.parameters;
      Servo s;
      s.joint = joint.name;
      s.channel = param_int(p, "channel");
      if (s.channel < 0 || s.channel > 15) {
        throw std::invalid_argument(joint.name + ": channel must be 0..15");
      }
      auto & c = s.calibration;
      c.min_us = param_double(p, "min_us", c.min_us);
      c.max_us = param_double(p, "max_us", c.max_us);
      c.angle_range_deg = param_double(p, "angle_range_deg", c.angle_range_deg);
      c.center_offset_us = param_double(p, "center_offset_us", c.center_offset_us);
      c.direction = param_int(p, "direction", 1) < 0 ? -1 : 1;
      c.min_limit_deg = param_double(p, "min_limit_deg", c.min_limit_deg);
      c.max_limit_deg = param_double(p, "max_limit_deg", c.max_limit_deg);
      if (c.min_limit_deg >= c.max_limit_deg || c.min_us >= c.max_us ||
        c.angle_range_deg <= 0.0)
      {
        throw std::invalid_argument(joint.name + ": inconsistent calibration/limits");
      }
      s.reset_rad =
        clamp_servo_angle_deg(c, param_double(p, "reset_deg", 0.0)) * DEG_TO_RAD;
      if (p.count("limp_start_deg")) {
        s.limp_start_deg = clamp_servo_angle_deg(c, param_double(p, "limp_start_deg", 0.0));
      }
      s.command = s.position = s.reset_rad;
      servos_.push_back(s);
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "invalid configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }

  if (servos_.empty()) {
    RCLCPP_FATAL(get_logger(), "no servo joints configured");
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    get_logger(), "%zu servos, %s", servos_.size(),
    mock_ ? "MOCK hardware" : ("PCA9685 on " + i2c_device_).c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn Pca9685ServoSystem::on_configure(const rclcpp_lifecycle::State &)
{
  for (auto & s : servos_) {
    s.command = s.position = s.reset_rad;
    s.applied_us = -1.0;
  }
  if (mock_) {
    return CallbackReturn::SUCCESS;
  }
  try {
    pca_.open(i2c_device_, i2c_address_);
    pca_.set_frequency(pwm_frequency_);
    // Servos still holding from an earlier run keep holding until their turn to start,
    // so the arm doesn't drop. Channels that aren't ours are switched off.
    for (int ch = 0; ch < 16; ++ch) {
      if (std::none_of(
          servos_.begin(), servos_.end(), [ch](const Servo & s) {return s.channel == ch;}))
      {
        pca_.set_duty(ch, 0.0);
      }
    }
    RCLCPP_INFO(get_logger(), "PCA9685 at 0x%02x, %.1f Hz", i2c_address_, pca_.frequency());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "PCA9685 setup failed: %s", e.what());
    pca_.close();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Pca9685ServoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_outputs();
  pca_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Pca9685ServoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // write() switches the servos on one by one. Not done here, as waiting would stall the tracks.
  try {
    find_last_positions();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "can't read the servos' positions: %s", e.what());
    return CallbackReturn::ERROR;
  }
  starter_.reset(start_interval_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn Pca9685ServoSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  remember(steady_seconds(), true);
  return CallbackReturn::SUCCESS;  // servos hold their last position
}

CallbackReturn Pca9685ServoSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  remember(steady_seconds(), true);
  release_outputs();
  pca_.close();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Pca9685ServoSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & s : servos_) {
    out.emplace_back(s.joint, HW_IF_POSITION, &s.position);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface>
Pca9685ServoSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (auto & s : servos_) {
    out.emplace_back(s.joint, HW_IF_POSITION, &s.command);
  }
  return out;
}

return_type Pca9685ServoSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  return return_type::OK;  // position state is updated in apply()
}

return_type Pca9685ServoSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  try {
    const std::size_t started = starter_.update(steady_seconds(), servos_.size());
    for (std::size_t i = 0; i < started; ++i) {
      auto & s = servos_[i];
      if (s.applied_us < 0.0) {
        RCLCPP_INFO(
          get_logger(), "starting servo %zu of %zu: %s", i + 1, servos_.size(), s.joint.c_str());
      }
      if (std::isfinite(s.command)) {
        apply(s, s.command);
      }
    }
    remember(steady_seconds(), false);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "servo write failed: %s", e.what());
    return return_type::ERROR;
  }
  return return_type::OK;
}

void Pca9685ServoSystem::apply(Servo & s, double angle_rad)
{
  const double deg = clamp_servo_angle_deg(s.calibration, angle_rad * RAD_TO_DEG);
  const double us = servo_angle_deg_to_pulse_us(s.calibration, deg);
  if (us != s.applied_us) {
    if (!mock_ && pca_.is_open()) {
      pca_.set_pulse_width_us(s.channel, us);
    }
    s.applied_us = us;
  }
  s.position = deg * DEG_TO_RAD;
}

void Pca9685ServoSystem::find_last_positions()
{
  saved_ = state_file_.empty() ? ServoPulses() : load_pulses(state_file_);
  for (auto & s : servos_) {
    const auto & c = s.calibration;
    double us = mock_ || !pca_.is_open() ? 0.0 : pca_.pulse_width_us(s.channel);
    const bool limp = us <= 0.0;
    const char * from = "still holding";
    if (limp && saved_.count(s.channel)) {
      us = saved_.at(s.channel);
      from = "as saved";
    }
    const bool known = us >= c.min_us - 5.0 && us <= c.max_us + 5.0;
    s.start_us = known ? us : -1.0;
    double deg = known ?
      clamp_servo_angle_deg(c, pulse_us_to_servo_angle_deg(c, us)) : s.reset_rad * RAD_TO_DEG;
    if (!known) {
      from = "its reset angle";
    }
    if (limp && s.limp_start_deg) {
      deg = *s.limp_start_deg;
      from = "its angle for a limp start";
    }
    s.command = s.position = deg * DEG_TO_RAD;
    s.applied_us = -1.0;
    RCLCPP_INFO(get_logger(), "%s starts at %.1f deg, %s", s.joint.c_str(), deg, from);
  }
}

void Pca9685ServoSystem::remember(double now, bool wait)
{
  if (state_file_.empty()) {
    return;
  }
  if (saving_.valid()) {
    if (!wait && saving_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    if (!saving_.get()) {
      RCLCPP_ERROR(get_logger(), "can't save the servos' positions in %s", state_file_.c_str());
      state_file_.clear();
      return;
    }
  }
  if (!wait && now - last_save_ < 1.0) {
    return;
  }
  ServoPulses pulses;
  for (const auto & s : servos_) {
    const double us = s.applied_us >= 0.0 ? s.applied_us : s.start_us;
    if (us >= 0.0) {
      pulses[s.channel] = us;
    }
  }
  if (pulses == saved_ || pulses.empty()) {
    return;
  }
  saved_ = pulses;
  last_save_ = now;
  // In another thread: a slow SD card would stall the tracks.
  saving_ = std::async(std::launch::async, save_pulses, state_file_, pulses);
  if (wait && !saving_.get()) {
    RCLCPP_ERROR(get_logger(), "can't save the servos' positions in %s", state_file_.c_str());
  }
}

void Pca9685ServoSystem::release_outputs()
{
  if (!release_on_shutdown_ || mock_ || !pca_.is_open()) {
    return;  // default: keep holding pose so the arm doesn't drop
  }
  try {
    pca_.all_off();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "failed to release servos: %s", e.what());
  }
}

}  // namespace rasptank_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  rasptank_hardware::Pca9685ServoSystem, hardware_interface::SystemInterface)
