#include <gtest/gtest.h>

#include "rasptank_hardware/mapping.hpp"
#include "rasptank_hardware/track_params.hpp"

using rasptank_hardware::MotorCalibration;
using rasptank_hardware::MotorOutput;
using rasptank_hardware::ServoCalibration;
using rasptank_hardware::TrackMotorDriver;
using rasptank_hardware::achieved_velocity;
using rasptank_hardware::motor_calibration;
using rasptank_hardware::servo_angle_deg_to_pulse_us;
using rasptank_hardware::velocity_to_motor_output;

// Values from pi_robot/configs/sub/servo_control_rasptank_pro.json (ShoulderLift).
ServoCalibration shoulder_lift()
{
  ServoCalibration c;
  c.min_us = 800;
  c.max_us = 2200;
  c.angle_range_deg = 126;
  c.min_limit_deg = -63;
  c.max_limit_deg = 45;
  return c;
}

TEST(ServoMapping, CentreIsMidPulse)
{
  EXPECT_DOUBLE_EQ(servo_angle_deg_to_pulse_us(shoulder_lift(), 0.0), 1500.0);
}

TEST(ServoMapping, MatchesLegacyPythonFormula)
{
  // pi_robot: us = (deg*dir/range)*(max-min) + (min+max)/2 + offset
  EXPECT_NEAR(servo_angle_deg_to_pulse_us(shoulder_lift(), 30.0), 1833.333, 1e-3);
  EXPECT_NEAR(servo_angle_deg_to_pulse_us(shoulder_lift(), -63.0), 800.0, 1e-9);
}

TEST(ServoMapping, ClampsToSoftLimits)
{
  const auto c = shoulder_lift();
  EXPECT_DOUBLE_EQ(servo_angle_deg_to_pulse_us(c, 90.0), servo_angle_deg_to_pulse_us(c, 45.0));
  EXPECT_DOUBLE_EQ(servo_angle_deg_to_pulse_us(c, -200.0), 800.0);
}

TEST(ServoMapping, DirectionAndOffset)
{
  auto c = shoulder_lift();
  c.direction = -1;
  c.center_offset_us = 25;
  EXPECT_NEAR(servo_angle_deg_to_pulse_us(c, 30.0), 1500.0 - 333.333 + 25.0, 1e-3);
}

TEST(ServoMapping, NeverLeavesPulseRange)
{
  auto c = shoulder_lift();
  c.center_offset_us = 500;
  EXPECT_DOUBLE_EQ(servo_angle_deg_to_pulse_us(c, 45.0), 2200.0);
}

MotorCalibration track()
{
  MotorCalibration c;
  c.max_velocity = 10.0;
  c.min_duty = 0.2;
  c.zero_threshold = 0.02;
  return c;
}

TEST(MotorMapping, ZeroAndTinyCommandsStop)
{
  EXPECT_EQ(velocity_to_motor_output(track(), 0.0), MotorOutput{});
  EXPECT_EQ(velocity_to_motor_output(track(), 0.1), MotorOutput{});
  EXPECT_DOUBLE_EQ(achieved_velocity(track(), 0.1), 0.0);
}

TEST(MotorMapping, FullSpeedSaturates)
{
  const auto out = velocity_to_motor_output(track(), 50.0);
  EXPECT_EQ(out.direction, 1);
  EXPECT_DOUBLE_EQ(out.duty, 1.0);
  EXPECT_DOUBLE_EQ(achieved_velocity(track(), 50.0), 10.0);
}

TEST(MotorMapping, DeadbandCompensation)
{
  const auto out = velocity_to_motor_output(track(), -5.0);
  EXPECT_EQ(out.direction, -1);
  EXPECT_DOUBLE_EQ(out.duty, 0.2 + 0.8 * 0.5);
}

TEST(MotorMapping, SlowCommandsRunAtTheSlowestSpeedAndSaySo)
{
  auto c = track();
  c.lowest_duty = 0.4;
  EXPECT_DOUBLE_EQ(slowest_velocity(c), 2.5);
  EXPECT_DOUBLE_EQ(velocity_to_motor_output(c, 1.0).duty, 0.4);
  EXPECT_DOUBLE_EQ(achieved_velocity(c, 1.0), 2.5);
  EXPECT_DOUBLE_EQ(achieved_velocity(c, -1.0), -2.5);
  EXPECT_DOUBLE_EQ(velocity_to_motor_output(c, 5.0).duty, 0.6);  // no effect above it
  EXPECT_DOUBLE_EQ(achieved_velocity(c, 5.0), 5.0);
  EXPECT_EQ(velocity_to_motor_output(c, 0.1), MotorOutput{});  // a stop stays a stop
  EXPECT_DOUBLE_EQ(achieved_velocity(c, 0.1), 0.0);
  c.lowest_duty = 0.1;  // below min_duty: no effect
  EXPECT_DOUBLE_EQ(slowest_velocity(c), 0.0);
}

TEST(MotorMapping, ReversedFlipsDirectionOnly)
{
  auto c = track();
  c.reversed = true;
  const auto out = velocity_to_motor_output(c, 5.0);
  EXPECT_EQ(out.direction, -1);
  EXPECT_DOUBLE_EQ(out.duty, 0.6);
  EXPECT_DOUBLE_EQ(achieved_velocity(c, 5.0), 5.0);  // reported in joint frame
}

TEST(MotorMapping, NonFiniteStops)
{
  EXPECT_EQ(velocity_to_motor_output(track(), std::nan("")), MotorOutput{});
  EXPECT_DOUBLE_EQ(achieved_velocity(track(), std::nan("")), 0.0);
}

MotorCalibration pushed()
{
  auto c = track();
  c.start_duty = 0.4;
  c.start_time = 0.1;
  return c;
}

TEST(StartPush, LastsForStartTimeThenRuns)
{
  TrackMotorDriver d(pushed());
  for (int i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(d.step(0.5, 0.02).duty, 0.4) << i;
  }
  EXPECT_DOUBLE_EQ(d.step(0.5, 0.02).duty, 0.2 + 0.8 * 0.05);
}

TEST(StartPush, NeverReducesDuty)
{
  TrackMotorDriver d(pushed());
  EXPECT_DOUBLE_EQ(d.step(10.0, 0.02).duty, 1.0);
}

TEST(StartPush, RepeatsAfterStopAndOnReversal)
{
  TrackMotorDriver d(pushed());
  for (int i = 0; i < 10; ++i) {d.step(0.5, 0.02);}
  EXPECT_EQ(d.step(0.0, 0.02), MotorOutput{});  // stopping is never pushed
  EXPECT_DOUBLE_EQ(d.step(0.5, 0.02).duty, 0.4);
  for (int i = 0; i < 10; ++i) {d.step(0.5, 0.02);}
  const auto out = d.step(-0.5, 0.02);
  EXPECT_EQ(out.direction, -1);
  EXPECT_DOUBLE_EQ(out.duty, 0.4);
}

TEST(StartPush, OffByDefault)
{
  TrackMotorDriver d(track());
  EXPECT_DOUBLE_EQ(d.step(0.5, 0.02).duty, 0.2 + 0.8 * 0.05);
}

TEST(TrackParams, ReadsAndValidates)
{
  const auto c = motor_calibration(
    {{"max_wheel_velocity", "8"}, {"min_duty", "0.25"}, {"start_duty", "0.4"},
      {"lowest_duty", "0.3"},
      {"start_time", "0.1"}, {"reversed", "true"}});
  EXPECT_DOUBLE_EQ(c.max_velocity, 8.0);
  EXPECT_DOUBLE_EQ(c.min_duty, 0.25);
  EXPECT_DOUBLE_EQ(c.lowest_duty, 0.3);
  EXPECT_DOUBLE_EQ(c.start_duty, 0.4);
  EXPECT_DOUBLE_EQ(c.start_time, 0.1);
  EXPECT_TRUE(c.reversed);
  EXPECT_THROW(motor_calibration({{"min_duty", "20"}}), std::invalid_argument);
  EXPECT_THROW(motor_calibration({{"start_time", "5"}}), std::invalid_argument);
  EXPECT_THROW(motor_calibration({{"max_wheel_velocity", "0"}}), std::invalid_argument);
}
