#include <gtest/gtest.h>

#include "rasptank_sim/track_motor.hpp"

using rasptank_sim::TrackMotor;

rasptank_hardware::MotorCalibration driver()
{
  rasptank_hardware::MotorCalibration c;
  c.max_velocity = 10.0;
  c.min_duty = 0.2;
  c.zero_threshold = 0.02;
  return c;
}

double run(TrackMotor & m, double command, int steps = 100)
{
  double v = 0.0;
  for (int i = 0; i < steps; ++i) {
    v = m.step(command, 0.02);
  }
  return v;
}

TEST(TrackMotor, StaysStuckBelowStiction)
{
  TrackMotor m(driver(), {0.34, 0.22, 0.05});
  EXPECT_DOUBLE_EQ(run(m, 1.0), 0.0);  // duty 0.28
  EXPECT_GT(run(m, 2.0), 0.5);         // duty 0.36
}

TEST(TrackMotor, KeepsMovingAtADutyThatCouldNotStartIt)
{
  TrackMotor m(driver(), {0.34, 0.22, 0.05});
  run(m, 5.0);
  EXPECT_GT(run(m, 1.0), 0.5);
}

TEST(TrackMotor, StopsAndSticksAgain)
{
  TrackMotor m(driver(), {0.34, 0.22, 0.05});
  run(m, 5.0);
  EXPECT_DOUBLE_EQ(run(m, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(run(m, 1.0), 0.0);
}

TEST(TrackMotor, ReverseMirrorsForward)
{
  TrackMotor f(driver(), {0.24, 0.15, 0.05});
  TrackMotor r(driver(), {0.24, 0.15, 0.05});
  EXPECT_DOUBLE_EQ(run(f, 6.0), -run(r, -6.0));
  EXPECT_LT(run(f, -6.0), -1.0);  // and it can change direction
}

TEST(TrackMotor, MoreFrictionIsSlower)
{
  TrackMotor left(driver(), {0.24, 0.15, 0.05});
  TrackMotor right(driver(), {0.34, 0.22, 0.05});
  EXPECT_GT(run(left, 6.0), run(right, 6.0));
}

TEST(TrackMotor, TunedDriverOvercomesUnevenTracks)
{
  auto l = driver(), r = driver();
  l.min_duty = 0.15; l.start_duty = 0.28; l.start_time = 0.1;
  r.min_duty = 0.22; r.start_duty = 0.38; r.start_time = 0.1;
  TrackMotor left(l, {0.24, 0.15, 0.05});
  TrackMotor right(r, {0.34, 0.22, 0.05});
  for (const double command : {1.0, 6.0, -1.0}) {
    EXPECT_NEAR(run(left, command), command, 1e-6);
    EXPECT_NEAR(run(right, command), command, 1e-6);
  }
}

TEST(TrackMotor, StallsBelowItsOwnLimitAndUnderLoad)
{
  auto d = driver();
  d.min_duty = 0.0;
  TrackMotor m(d, {0.36, 0.15, 0.05, 0.35, 32.0});
  EXPECT_NEAR(run(m, 5.0), 32.0 * 0.35 / 0.85, 1e-6);  // its own top speed, not the driver's
  EXPECT_GT(run(m, 3.6), 5.0);
  EXPECT_DOUBLE_EQ(run(m, 3.4), 0.0);
  for (int i = 0; i < 100; ++i) {m.step(4.4, 0.02, 0.1);}
  EXPECT_DOUBLE_EQ(m.step(4.4, 0.02, 0.1), 0.0);  // starts at 0.46 when turning
  EXPECT_GT(m.step(4.7, 0.02, 0.1), 0.0);
}
