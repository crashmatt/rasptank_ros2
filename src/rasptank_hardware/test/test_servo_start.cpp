#include <gtest/gtest.h>

#include "rasptank_hardware/servo_start.hpp"

using rasptank_hardware::ServoStarter;

TEST(ServoStarter, StartsOnePerInterval)
{
  ServoStarter s;
  s.reset(0.5);
  EXPECT_EQ(s.update(100.0, 3), 1u);
  EXPECT_EQ(s.update(100.4, 3), 1u);
  EXPECT_EQ(s.update(100.5, 3), 2u);
  EXPECT_EQ(s.update(100.9, 3), 2u);
  EXPECT_EQ(s.update(101.0, 3), 3u);
  EXPECT_EQ(s.update(200.0, 3), 3u);
}

TEST(ServoStarter, StalledLoopStillStartsOneAtATime)
{
  ServoStarter s;
  s.reset(0.5);
  s.update(0.0, 5);
  EXPECT_EQ(s.update(10.0, 5), 2u);
  EXPECT_EQ(s.update(10.02, 5), 2u);
  EXPECT_EQ(s.update(10.5, 5), 3u);
}

TEST(ServoStarter, ResetStartsAgain)
{
  ServoStarter s;
  s.reset(0.5);
  s.update(0.0, 2);
  s.update(0.5, 2);
  s.reset(0.5);
  EXPECT_EQ(s.update(0.6, 2), 1u);
}
