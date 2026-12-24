// ros2_control sensor for the MPU6050, read by imu_sensor_broadcaster.
//
// Exports accel (m/s^2) and gyro (rad/s) as measured. Gyro bias is NOT removed here:
// imu_bias_remover does that downstream, where it knows whether the tracks are stopped.
#pragma once

#include <string>

#include "hardware_interface/sensor_interface.hpp"
#include "rasptank_hardware/mpu6050.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rasptank_hardware
{

class Mpu6050Sensor : public hardware_interface::SensorInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Mpu6050Sensor)

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void export_sample(const ImuSample & sample);

  bool mock_ = false;
  std::string i2c_device_ = "/dev/i2c-1";
  int i2c_address_ = 0x68;
  Mpu6050Config config_;
  AccelCalibration accel_calibration_;
  Mpu6050 mpu_;
  int failed_reads_ = 0;
};

}  // namespace rasptank_hardware
