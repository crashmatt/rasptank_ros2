#include <gtest/gtest.h>

#include <limits>

#include "rasptank_control/obstacle_limiter.hpp"

using rasptank_control::ObstacleLimiter;
constexpr double INF = std::numeric_limits<double>::infinity();

// Speed allowed after three readings at this distance
double at(double distance, double speed = 0.4)
{
  ObstacleLimiter o;
  for (double t : {0.0, 0.1, 0.2}) {o.reading(t, distance);}
  return o.limit(0.2, speed);
}

TEST(ObstacleLimiter, SlowsDownThenStops)
{
  EXPECT_DOUBLE_EQ(at(INF), 0.4);
  EXPECT_DOUBLE_EQ(at(1.0), 0.4);
  EXPECT_LT(at(0.5), 0.4);
  EXPECT_GE(at(0.5), 0.2);
  EXPECT_EQ(at(0.35), 0.0);
  EXPECT_EQ(at(0.1), 0.0);
  EXPECT_EQ(at(-INF), 0.0);         // too close to measure
  EXPECT_DOUBLE_EQ(at(0.5, 0.05), 0.05);  // never faster than asked
}

TEST(ObstacleLimiter, ReversingIsAlwaysPossible)
{
  EXPECT_DOUBLE_EQ(at(0.1, -0.3), -0.3);
  ObstacleLimiter o;
  EXPECT_DOUBLE_EQ(o.limit(0.0, -0.3), -0.3);
}

TEST(ObstacleLimiter, NoForwardDrivingWithoutReadings)
{
  ObstacleLimiter o;
  EXPECT_EQ(o.limit(0.0, 0.3), 0.0);
  o.reading(1.0, 3.0);
  EXPECT_DOUBLE_EQ(o.limit(1.4, 0.3), 0.3);
  EXPECT_EQ(o.limit(1.6, 0.3), 0.0);
  o.reading(2.0, std::nan(""));
  EXPECT_EQ(o.limit(2.0, 0.3), 0.0);
}

TEST(ObstacleLimiter, JumpingReadingsDoNotHideAnObstacle)
{
  ObstacleLimiter o;
  o.reading(0.0, 0.3);
  o.reading(0.1, 2.0);
  o.reading(0.2, INF);
  EXPECT_EQ(o.limit(0.2, 0.3), 0.0);
  o.reading(0.3, 2.0);  // the near one is now four readings ago
  EXPECT_DOUBLE_EQ(o.limit(0.3, 0.3), 0.3);
}

TEST(ObstacleLimiter, DoesNotStutterAtTheEdge)
{
  ObstacleLimiter o({0.25, 0.4, 0.3, 0.2, 0.05, 1, 0.5});
  o.reading(0.0, 0.35);
  EXPECT_EQ(o.limit(0.0, 0.3), 0.0);
  o.reading(0.1, 0.38);
  EXPECT_EQ(o.limit(0.1, 0.3), 0.0);
  o.reading(0.2, 0.45);
  EXPECT_GT(o.limit(0.2, 0.3), 0.0);
}

// Drives at a wall 2 m away with tracks that run faster than commanded. Returns what is left.
double drive_at_wall(double asked, double faster, double * ratio = nullptr)
{
  ObstacleLimiter o;
  double distance = 2.0, speed = 0.0;
  std::deque<double> commands(20, 0.0);  // 0.2 s until the tracks react
  for (int i = 0; i < 2000; ++i) {
    const double t = i * 0.01;
    if (i % 10 == 0) {o.reading(t, distance + (i % 20 ? 0.005 : -0.005));}
    commands.push_back(o.limit(t, asked));
    speed += std::clamp(faster * commands.front() - speed, -0.004, 0.01);  // rolls out at 0.4 m/s^2
    commands.pop_front();
    distance -= speed * 0.01;
  }
  if (ratio) {*ratio = o.speed_ratio();}
  return distance;
}

TEST(ObstacleLimiter, StopsInTimeWithDelayAndCoasting)
{
  for (double asked : {0.2, 0.25, 0.3, 0.4}) {
    for (double faster : {0.9, 1.0, 1.2, 1.36, 1.6}) {
      const double left = drive_at_wall(asked, faster);
      EXPECT_GT(left, 0.23) << asked << " " << faster;
      EXPECT_LT(left, 0.40) << asked << " " << faster;
    }
  }
}

TEST(ObstacleLimiter, MeasuresTheRealSpeed)
{
  double ratio = 0.0;
  drive_at_wall(0.25, 1.36, &ratio);
  EXPECT_NEAR(ratio, 1.36, 0.12);
}

TEST(ObstacleLimiter, JumpsAreNotSpeed)
{
  ObstacleLimiter o;
  for (int i = 0; i < 30; ++i) {
    o.reading(0.1 * i, i % 7 ? 3.0 : 2.0);
    o.limit(0.1 * i, 0.3);
  }
  EXPECT_LE(o.speed_ratio(), 1.2);
}
