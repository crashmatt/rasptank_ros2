#include <gtest/gtest.h>

#include <cmath>

#include "rasptank_hardware/ultrasonic.hpp"

using rasptank_hardware::echo_to_range;

TEST(Ultrasonic, ConvertsPulseToDistance)
{
  EXPECT_NEAR(echo_to_range(5.831e-3, 0.02, 4.0), 1.0, 1e-3);
  EXPECT_NEAR(echo_to_range(1.749e-3, 0.02, 4.0), 0.3, 1e-3);
}

TEST(Ultrasonic, NothingInRangeIsPlusInfinity)
{
  const double r = echo_to_range(0.038, 0.02, 4.0);
  EXPECT_TRUE(std::isinf(r) && r > 0);
}

TEST(Ultrasonic, TooCloseIsMinusInfinity)
{
  const double r = echo_to_range(50e-6, 0.02, 4.0);
  EXPECT_TRUE(std::isinf(r) && r < 0);
}
