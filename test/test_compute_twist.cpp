/**
 * Copyright (C) 2026 A. Freire
 *
 * This file is part of RobotOne
 *
 * RobotOne is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RobotOne is distributed in the hope that it will be useful
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with RobotOne. If not, see <http://www.gnu.org/licenses/>.
 *
 * @file test_compute_twist.cpp
 * @brief Tests of the arithmetic from a gamepad message to velocities
 *
 */
#include <gtest/gtest.h>

#include <vector>

#include "robotone_teleop/robotone_teleop_twist.hpp"

using robotone::teleop::RobotoneTeleopTwist;

namespace
{
// The layout and speeds of the real robot: left stick, X (2) to enable, A (0) for the high speed
RobotoneTeleopTwist::Config RealRobot()
{
  RobotoneTeleopTwist::Config config;
  config.enable_button = 2;
  config.enable_high_speed_button = 0;
  config.linear_axis = 1;
  config.angular_axis = 0;
  config.linear_scale = 0.18;
  config.linear_high_speed_scale = 0.35;
  config.angular_scale = 0.35;
  config.angular_high_speed_scale = 0.8;
  return config;
}

sensor_msgs::msg::Joy Gamepad(
  float turn, float drive, const std::vector<int> & pressed, size_t buttons = 11)
{
  sensor_msgs::msg::Joy joy;
  joy.axes = {turn, drive, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
  joy.buttons.assign(buttons, 0);
  for (const int button : pressed) {
    joy.buttons[button] = 1;
  }
  return joy;
}
}  // namespace

TEST(ComputeTwist, StandsStillWithoutTheEnableButton)
{
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(1.0, 1.0, {}), RealRobot());
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.z, 0.0);
}

TEST(ComputeTwist, HighSpeedButtonAloneDoesNotDrive)
{
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(1.0, 1.0, {0}), RealRobot());
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.z, 0.0);
}

TEST(ComputeTwist, NormalSpeedWithTheEnableButton)
{
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(0.5, 1.0, {2}), RealRobot());
  EXPECT_NEAR(twist.linear.x, 0.18, 1e-9);
  EXPECT_NEAR(twist.angular.z, 0.175, 1e-9);
}

TEST(ComputeTwist, HighSpeedWithBothButtons)
{
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(0.5, -1.0, {0, 2}), RealRobot());
  EXPECT_NEAR(twist.linear.x, -0.35, 1e-9);
  EXPECT_NEAR(twist.angular.z, 0.4, 1e-9);
}

TEST(ComputeTwist, OnlyForwardAndTurnAreEverSet)
{
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(1.0, 1.0, {0, 2}), RealRobot());
  EXPECT_DOUBLE_EQ(twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(twist.linear.z, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.y, 0.0);
}

TEST(ComputeTwist, GamepadWithoutTheEnableButtonNeverDrives)
{
  // Only two buttons: button 2 does not exist
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(1.0, 1.0, {0}, 2), RealRobot());
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.z, 0.0);
}

TEST(ComputeTwist, MissingHighSpeedButtonMeansNormalSpeed)
{
  auto config = RealRobot();
  config.enable_high_speed_button = 500000000;  // Crashed the node before
  auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(0.0, 1.0, {2}), config);
  EXPECT_NEAR(twist.linear.x, 0.18, 1e-9);

  config.enable_high_speed_button = -1;  // No high speed button at all
  twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(0.0, 1.0, {0, 2}), config);
  EXPECT_NEAR(twist.linear.x, 0.18, 1e-9);
}

TEST(ComputeTwist, MissingAxisGivesZeroForThatVelocity)
{
  auto config = RealRobot();
  config.linear_axis = 40;  // The gamepad has 8
  const auto twist = RobotoneTeleopTwist::ComputeTwist(Gamepad(1.0, 1.0, {2}), config);
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_NEAR(twist.angular.z, 0.35, 1e-9);
}

TEST(ComputeTwist, EmptyMessageIsAStop)
{
  const auto twist =
    RobotoneTeleopTwist::ComputeTwist(sensor_msgs::msg::Joy(), RealRobot());
  EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(twist.angular.z, 0.0);
}
