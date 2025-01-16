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
 * @version 0.0.0-alpha.1
 * @date 2025-01-16
 * @brief
 *
 */

#include "robotone_teleop/robtone_teleop_twist.hpp"

using namespace robotone::teleop;

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
    : rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Twist Node ...");

  // Declare the parameters with no value
  this->declare_parameter("topic_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("debug", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("has_enable_button", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("enable_button", rclcpp::PARAMETER_INTEGER);
  this->declare_parameter("enable_high_speed", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("publish_stamped_twist", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("frame_name", rclcpp::PARAMETER_STRING);

  //TODO finish parameters definition
  // For map type parameter we need to declare default values
  this->declare_parameter("linear_axis", default_linear_map);
  this->declare_parameter("angular_axis", default_angular_map);
  this->declare_parameter("scale_linear", scale_default_linear_map);
  this->declare_parameter("scale_linear_high", scale_default_linear_high);
  this->declare_parameter("scale_angular", scale_default_angular);
  this->declare_parameter("scale_angular_high", scale_default_angular_high);

  // Get the value of "topic_name"
  if (this->get_parameter("topic_name", config_.topic_name))
  {
    if (config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
    {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>() == true, "Topic name is : %s",
        config_.topic_name.as_string().c_str());
    }
    else if (config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
    {
      RCLCPP_ERROR(this->get_logger(), "Parameter 'topic_name' is not set");
    }
    else if (config_.topic_name.get_value<std::string>().empty())
    {
      RCLCPP_ERROR(this->get_logger(), "Parameter topic name is empty");
    }
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), " Failed to get parameter 'topic_name'");
  }

  //Verify whether to require an enable button to allow movement
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.has_enable_button.get_value<bool>() == true,
    "Has an enable button set: %s", config_.has_enable_button.value_to_string().c_str());

  // Verify the configuration the enable button
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.enable_button.get_value<int>() < 0,
    "Enable button set wrong value (%s), it is going to be set to 0",
    config_.enable_button.value_to_string().c_str());

  // Set the enable_button to 0
  if (config_.enable_button.get_value<int>() < 0)
  {
    int zero_ = 0;
    std::vector<rclcpp::Parameter> parameter;
    parameter.push_back(rclcpp::Parameter("enable_button", zero_));
    this->set_parameters(parameter);
  }

  // Verify the configuration the enable_button
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.enable_button.get_value<int>() < 0,
    "Enable button set wrong value (%s), it is going to be set to 0",
    config_.enable_button.value_to_string().c_str());

  // Set the enable_button to 0
  if (config_.enable_button.get_value<int>() < 0)
  {
    int zero_ = 0;
    std::vector<rclcpp::Parameter> parameter;
    parameter.push_back(rclcpp::Parameter("enable_button", zero_));
    this->set_parameters(parameter);
  }

  // Verify the configuration the enable_high_button
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.enable_high_speed.get_value<int>() < 0,
    "Enable high speed button set wrong value (%s), it is going to be set to 1",
    config_.enable_high_speed.value_to_string().c_str());

  // Set the enable_button to 1
  if (config_.enable_high_speed.get_value<int>() < 0)
  {
    int one_ = 1;
    std::vector<rclcpp::Parameter> parameter;
    parameter.push_back(rclcpp::Parameter("enable_high_speed", one_));
    this->set_parameters(parameter);
  }

  //Verify debug parameter
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.debug.get_value<bool>() == true, "Debug Mode: %s",
    config_.debug.value_to_string().c_str());
}