#include <gtest/gtest.h>

#include <cmath>

#include "rasptank_control/gyro_bias.hpp"

using rasptank_control::GyroBias;
using rasptank_control::Vec3;

struct Robot
{
  GyroBias g;
  double t = 0.0, offset = 0.03;
  std::optional<Vec3> out;

  // Turn at rate (plus a wobble) for some seconds
  void run(double seconds, bool stopped, double rate = 0.0, double wobble = 0.0, double shake = 0.0)
  {
    for (int i = 0; i < std::lround(seconds / 0.02); ++i) {
      t += 0.02;
      const double noise = 0.001 * std::sin(i * 1.7), s = std::sin(i * 0.3);
      out = g.step(
        t, stopped, {-0.06 + noise, 0.0, offset + rate + noise + wobble * s},
        {0.02 * noise, shake * s, 9.8});
    }
  }
  double bias() {return (*g.bias())[2];}
};

TEST(GyroBias, CalibratesAtRestThenHoldsWhileDriving)
{
  Robot r;
  r.run(0.9, true);
  EXPECT_FALSE(r.out);
  r.run(0.5, true);
  EXPECT_NEAR(r.bias(), 0.03, 0.001);
  EXPECT_EQ((*r.out)[2], 0.0);
  r.run(5, false, 0.05);
  EXPECT_NEAR((*r.out)[2], 0.05, 0.003);
  EXPECT_NEAR(r.bias(), 0.03, 0.001);
}

TEST(GyroBias, DoesNotLearnFromMovementWithStoppedTracks)
{
  Robot r;
  r.run(2, true);
  r.run(3, true, 0.5, 0.05);      // turned by hand
  EXPECT_NEAR(r.bias(), 0.03, 0.001);
  EXPECT_GT((*r.out)[2], 0.4);    // and the turn is passed on
  r.run(3, true, 0.0, 0.0, 0.5);  // shaken
  EXPECT_FALSE(r.g.at_rest());
  r.run(2, true);
  EXPECT_TRUE(r.g.at_rest());
}

TEST(GyroBias, WaitsForRestBeforeTheFirstCalibration)
{
  Robot r;
  r.run(5, true, 0.2, 0.05);
  EXPECT_FALSE(r.out);
  r.run(5, false);
  EXPECT_FALSE(r.out);
  r.run(1.5, true);
  EXPECT_NEAR(r.bias(), 0.03, 0.001);
}

TEST(GyroBias, DoesNotTakeASteadyTurnForAnOffset)
{
  Robot r;
  r.run(2, true);
  r.run(8, true, 0.1);  // smooth, like on a turntable
  EXPECT_NEAR(r.bias(), 0.03, 0.001);
  EXPECT_NEAR((*r.out)[2], 0.1, 0.003);
  r.run(5, true, 0.1);  // too long for a turn: the offset was wrong
  EXPECT_NEAR(r.bias(), 0.13, 0.002);
}

TEST(GyroBias, FollowsSlowDrift)
{
  Robot r;
  for (int i = 0; i < 60; ++i) {r.run(1, true); r.offset += 0.0005;}
  EXPECT_NEAR(r.bias(), r.offset, 0.003);
}
