#include <gtest/gtest.h>

#include <deque>

#include "rasptank_control/heading_controller.hpp"

using rasptank_control::HeadingController;
using rasptank_control::vertical_rate;

// Robot that turns at gain * command + drift, with a 0.1 s lag. Returns {rate, heading}.
std::pair<double, double> simulate(
  HeadingController & c, double command, double gain, double drift, double seconds)
{
  double rate = 0.0, heading = 0.0;
  for (double t = 0.0; t < seconds; t += 0.02) {
    rate += (gain * c.step(command, rate, 0.02) + drift - rate) * 0.2;
    heading += rate * 0.02;
  }
  return {rate, heading};
}

TEST(HeadingController, HoldsAStraightLineAgainstDrift)
{
  HeadingController c;
  const auto [rate, heading] = simulate(c, 0.0, 0.83, -0.1, 5.0);
  EXPECT_NEAR(rate, 0.0, 0.001);
  EXPECT_LT(std::abs(heading), 0.07);  // uncorrected: 0.5 rad and growing
}

TEST(HeadingController, ReachesCommandedTurnDespiteSkid)
{
  HeadingController c;
  EXPECT_NEAR(simulate(c, 1.0, 0.83, 0.0, 5.0).first, 1.0, 0.01);
}

TEST(HeadingController, StaysStableWithSlowSensorAndMotors)
{
  // 0.1 s of pure delay on top of a 0.1 s lag, and a robot that turns more than commanded.
  HeadingController c;
  std::deque<double> delayed(5, 0.0);
  double rate = 0.0, late_peak = 0.0;
  for (int i = 0; i < 500; ++i) {
    delayed.push_back(rate);
    const double out = c.step(0.5, delayed.front(), 0.02);
    delayed.pop_front();
    rate += (1.2 * out - rate) * 0.2;
    if (i > 250) {late_peak = std::max(late_peak, std::abs(rate - 0.5));}
  }
  EXPECT_LT(late_peak, 0.01);
}

TEST(HeadingController, CorrectionIsLimitedAndRecovers)
{
  HeadingController c;
  double out = 0.0;
  for (int i = 0; i < 1000; ++i) {out = c.step(0.0, -1.0, 0.02);}  // spun round by hand
  EXPECT_DOUBLE_EQ(out, 0.8);
  EXPECT_TRUE(c.saturated());
  simulate(c, 0.0, 0.83, 0.0, 5.0);
  EXPECT_FALSE(c.saturated());
}

TEST(HeadingController, ResetForgetsError)
{
  HeadingController c;
  for (int i = 0; i < 100; ++i) {c.step(0.0, -0.5, 0.02);}
  c.reset();
  EXPECT_DOUBLE_EQ(c.step(0.0, 0.0, 0.02), 0.0);
}

TEST(VerticalRate, WorksForAnyMounting)
{
  const double h = std::sqrt(0.5);
  EXPECT_NEAR(vertical_rate(0, 0, 0, 1, 0.1, 0.2, 0.3), 0.3, 1e-12);   // level
  EXPECT_NEAR(vertical_rate(1, 0, 0, 0, 0.1, 0.2, 0.3), -0.3, 1e-12);  // upside down
  EXPECT_NEAR(vertical_rate(h, 0, 0, h, 0.1, 0.2, 0.3), 0.2, 1e-12);   // rolled 90: y is up
  EXPECT_NEAR(vertical_rate(0, 0, h, h, 0.1, 0.2, 0.3), 0.3, 1e-12);   // yaw makes no difference
}
