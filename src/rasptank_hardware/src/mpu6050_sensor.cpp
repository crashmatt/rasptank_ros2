#include "rasptank_hardware/mpu6050_sensor.hpp"

#include <exception>
#include <stdexcept>

#include "rasptank_hardware/params.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rasptank_hardware
{

using hardware_interface::return_type;
using CallbackReturn = hardware_interface::SensorInterface::CallbackReturn;

namespace
{
const char * const AXES[3] = {"x", "y", "z"};

// Consecutive bad reads before the sensor is declared failed (0.1 s at 50 Hz).
constexpr int MAX_FAILED_READS = 5;

// Mock: robot standing still and level, with a gyro bias for imu_bias_remover to find.
const ImuSample MOCK_SAMPLE{{{0.0, 0.0, 9.80665}}, {{0.01, -0.02, 0.03}}};
}  // namespace

CallbackReturn Mpu6050Sensor::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SensorInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const auto & hw = info_.hardware_parameters;
    mock_ = param_bool(hw, "mock_hardware", false);
    i2c_device_ = param_str(hw, "i2c_device", i2c_device_);
    i2c_address_ = param_int(hw, "i2c_address", i2c_address_);
    config_.accel_range_g = param_int(hw, "accel_range_g", config_.accel_range_g);
    config_.gyro_range_dps = param_int(hw, "gyro_range_dps", config_.gyro_range_dps);
    config_.dlpf_hz = param_int(hw, "dlpf_hz", config_.dlpf_hz);
    for (std::size_t i = 0; i < 3; ++i) {
      const std::string axis = AXES[i];
      accel_calibration_.offset[i] = param_double(hw, "accel_offset_" + axis, 0.0);
      accel_calibration_.scale[i] = param_double(hw, "accel_scale_" + axis, 1.0);
    }
    // Reject bad settings now, in mock mode too, rather than on the robot.
    accel_config_reg(config_.accel_range_g);
    gyro_config_reg(config_.gyro_range_dps);
    dlpf_config_reg(config_.dlpf_hz);
    if (info_.sensors.size() != 1) {
      throw std::invalid_argument("exactly one <sensor> is required");
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "invalid configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    get_logger(), "%s", mock_ ? "MOCK hardware" : ("MPU6050 on " + i2c_device_).c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn Mpu6050Sensor::on_configure(const rclcpp_lifecycle::State &)
{
  failed_reads_ = 0;
  try {
    if (!mock_) {
      mpu_.open(i2c_device_, i2c_address_, config_);
      if (mpu_.who_am_i() != 0x68) {
        RCLCPP_WARN(
          get_logger(), "WHO_AM_I is 0x%02x, not 0x68: probably an MPU6050 clone",
          mpu_.who_am_i());
      }
      const auto frame = mpu_.read_frame();
      if (frame_is_asleep(frame)) {
        throw std::runtime_error("MPU6050: no measurements after setup");
      }
      export_sample(convert_frame(frame, config_, accel_calibration_));
    } else {
      export_sample(MOCK_SAMPLE);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "setup failed: %s", e.what());
    mpu_.close();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Mpu6050Sensor::on_cleanup(const rclcpp_lifecycle::State &)
{
  mpu_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Mpu6050Sensor::on_shutdown(const rclcpp_lifecycle::State &)
{
  mpu_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Mpu6050Sensor::on_error(const rclcpp_lifecycle::State &)
{
  mpu_.close();
  return CallbackReturn::SUCCESS;  // back to unconfigured, so it can be configured again
}

return_type Mpu6050Sensor::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (mock_) {
    return return_type::OK;  // constant, set in on_configure()
  }
  try {
    const auto frame = mpu_.read_frame();
    if (frame_is_asleep(frame)) {
      throw std::runtime_error("MPU6050: all zeros, the chip has reset (supply dip?)");
    }
    export_sample(convert_frame(frame, config_, accel_calibration_));
    failed_reads_ = 0;
  } catch (const std::exception & e) {
    ++failed_reads_;
    RCLCPP_WARN(
      get_logger(), "read failed (%d/%d): %s", failed_reads_, MAX_FAILED_READS, e.what());
    if (failed_reads_ >= MAX_FAILED_READS) {
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

void Mpu6050Sensor::export_sample(const ImuSample & sample)
{
  const std::string prefix = info_.sensors[0].name + "/";
  for (std::size_t i = 0; i < 3; ++i) {
    set_state(prefix + "linear_acceleration." + AXES[i], sample.accel[i]);
    set_state(prefix + "angular_velocity." + AXES[i], sample.gyro[i]);
    set_state(prefix + "orientation." + AXES[i], 0.0);
  }
  // The broadcaster needs orientation interfaces. The chip has no orientation, so this is
  // a placeholder; controllers.yaml marks it "not available" with covariance[0] = -1.
  set_state(prefix + "orientation.w", 1.0);
}

}  // namespace rasptank_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rasptank_hardware::Mpu6050Sensor, hardware_interface::SensorInterface)
