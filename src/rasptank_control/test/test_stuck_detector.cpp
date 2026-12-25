#include <gtest/gtest.h>

#include "rasptank_control/stuck_detector.hpp"

using rasptank_control::StuckDetector;

bool run(StuckDetector & d, double commanded, double measured, double seconds)
{
  for (double t = 0.0; t < seconds; t += 0.02) {d.step(commanded, measured, 0.02);}
  return d.stuck();
}

TEST(StuckDetector, StopsATurnThatDoesNotHappen)
{
  for (double direction : {1.0, -1.0}) {
    StuckDetector d;
    EXPECT_FALSE(run(d, direction, 0.01, 0.9));
    EXPECT_TRUE(run(d, direction, 0.01, 0.2));
  }
}

TEST(StuckDetector, IgnoresNormalDriving)
{
  StuckDetector d;
  EXPECT_FALSE(run(d, 1.0, 0.0, 0.5));   // slow to start
  EXPECT_FALSE(run(d, 1.0, 0.8, 5.0));
  EXPECT_FALSE(run(d, 1.0, 0.0, 0.5));   // counts from zero again
  EXPECT_FALSE(run(d, 0.0, 0.0, 5.0));   // straight
  EXPECT_FALSE(run(d, 0.2, 0.0, 5.0));   // too gentle to judge
}

TEST(StuckDetector, StaysStoppedUntilReset)
{
  StuckDetector d;
  run(d, 1.0, 0.0, 1.1);
  EXPECT_TRUE(run(d, 1.0, 1.0, 1.0));
  d.reset();
  EXPECT_FALSE(run(d, 1.0, 1.0, 1.0));
}

TEST(StuckDetector, CanBeSwitchedOff)
{
  StuckDetector d({0.3, 0.1, 0.0});
  EXPECT_FALSE(run(d, 1.0, 0.0, 5.0));
}
