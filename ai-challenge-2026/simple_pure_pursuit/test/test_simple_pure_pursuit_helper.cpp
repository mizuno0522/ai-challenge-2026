#include "simple_pure_pursuit/simple_pure_pursuit.hpp"

#include <cmath>

#include <gtest/gtest.h>

using simple_pure_pursuit::calcLookaheadDistance;
using simple_pure_pursuit::calcSteeringAngle;
using simple_pure_pursuit::zeroAckermannControlCommand;

TEST(CalcLookaheadDistance, ScalesWithSpeedAndGain)
{
  EXPECT_DOUBLE_EQ(calcLookaheadDistance(1.0, 5.0, 1.0), 6.0);
  EXPECT_DOUBLE_EQ(calcLookaheadDistance(2.0, 5.0, 1.0), 11.0);
  EXPECT_DOUBLE_EQ(calcLookaheadDistance(1.0, 0.0, 1.0), 1.0);
}

TEST(CalcSteeringAngle, ZeroAlphaGivesZeroSteering)
{
  EXPECT_NEAR(calcSteeringAngle(0.0, 2.14, 5.0), 0.0, 1e-12);
}

TEST(CalcSteeringAngle, IsOddInAlpha)
{
  const double positive = calcSteeringAngle(0.3, 2.14, 5.0);
  const double negative = calcSteeringAngle(-0.3, 2.14, 5.0);
  EXPECT_GT(positive, 0.0);
  EXPECT_NEAR(positive, -negative, 1e-12);
}

TEST(CalcSteeringAngle, MatchesPurePursuitFormula)
{
  const double alpha = 0.4;
  const double wheel_base = 2.14;
  const double lookahead_distance = 8.0;
  const double expected =
    std::atan2(2.0 * wheel_base * std::sin(alpha), lookahead_distance);
  EXPECT_DOUBLE_EQ(calcSteeringAngle(alpha, wheel_base, lookahead_distance), expected);
}

TEST(ZeroAckermannControlCommand, AllFieldsAreZeroed)
{
  const auto cmd = zeroAckermannControlCommand(rclcpp::Time(0, 0));
  EXPECT_DOUBLE_EQ(cmd.longitudinal.speed, 0.0);
  EXPECT_DOUBLE_EQ(cmd.longitudinal.acceleration, 0.0);
  EXPECT_DOUBLE_EQ(cmd.lateral.steering_tire_angle, 0.0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
