/**
 * Copyright (C) 2025 A. Freire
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
 * along with [Project Name].  If not, see <http://www.gnu.org/licenses/>.
 *
 * @file robtone_teleop_twist.cpp
 * @version X.XX.XX
 * @date 2025-01-15
 * @brief
 *
 */

#include "robotone_teleop/robtone_teleop_twist.hpp"

using namespace robotone::teleop;

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
    : rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Node ...");

  // Declare the parameters with no value
  this->declare_parameter("topic_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("debug", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("has_enable_button", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("enable_button", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("enable_high_speed", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("publish_stamped_twist", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("frame_name", rclcpp::PARAMETER_STRING);

  //TODO finish parameters definition
  // For map type parameter we need to declare default values
  this->declare_parameter("linear_axis", default_linear_map);
  this->declare_parameter("angular_axis", default_angular_map);
}
