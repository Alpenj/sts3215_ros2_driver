#include <gtest/gtest.h>

#include "sts3215_ros2/conversions.hpp"

using namespace sts3215_ros2;

TEST(Conversions, CentreTickIsZeroRad) {
  EXPECT_DOUBLE_EQ(ticks_to_rad(2048), 0.0);
  EXPECT_EQ(rad_to_ticks(0.0), 2048);
}

TEST(Conversions, QuarterTurn) {
  EXPECT_NEAR(ticks_to_rad(3072), M_PI / 2, 1e-12);
  EXPECT_EQ(rad_to_ticks(-M_PI / 2), 1024);
}

TEST(Conversions, RoundTripEveryTick) {
  for (int t = 0; t < 4096; ++t) EXPECT_EQ(rad_to_ticks(ticks_to_rad(t)), t);
}

TEST(Conversions, Clamp) {
  EXPECT_EQ(clamp_ticks(5000, 0, 4095).ticks, 4095);
  EXPECT_TRUE(clamp_ticks(5000, 0, 4095).clamped);
  EXPECT_EQ(clamp_ticks(-3, 0, 4095).ticks, 0);
  EXPECT_FALSE(clamp_ticks(100, 0, 4095).clamped);
}
