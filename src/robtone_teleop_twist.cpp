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
 * @version 0.0.1
 * @date 2025-01-16
 * @note No notes add by developer
 * @brief
 *
 */

#include <msg/twist.hpp>>

#include "robotone_teleop/robtone_teleop_twist.hpp"

using namespace robotone::teleop;

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
: rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Twist Node ...");

  //TASK [] validate subscription_name
  // Declare the parameters with no value
  this->declare_parameter("topic_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("subscription_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("debug", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("enable_button", rclcpp::PARAMETER_INTEGER);
  this->declare_parameter("enable_high_speed_button", rclcpp::PARAMETER_INTEGER);
  this->declare_parameter("publish_stamped_twist", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("frame_name", rclcpp::PARAMETER_STRING);

  // For map type parameter we need to declare default values
  this->declare_parameter("linear_axis", default_linear_map);
  this->declare_parameter("angular_axis", default_angular_map);
  this->declare_parameter("scale_linear", scale_default_linear_map);
  this->declare_parameter("scale_linear_high", scale_default_linear_high);
  this->declare_parameter("scale_angular", scale_default_angular);
  this->declare_parameter("scale_angular_high", scale_default_angular_high);

  // Get the value of "topic_name"
  if (this->get_parameter("topic_name", config_.topic_name)) {
    if (config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>() == true, "Topic name is : %s",
        config_.topic_name.as_string().c_str());
    } else if (config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      RCLCPP_ERROR(this->get_logger(), "Parameter 'topic_name' is not set");
    } else if (config_.topic_name.get_value<std::string>().empty()) {
      RCLCPP_ERROR(this->get_logger(), "Parameter topic name is empty");
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), " Failed to get parameter 'topic_name'");
  }

  // Verify the configuration the enable button
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.enable_button.get_value<int>() < 0,
    "Enable button set wrong value (%s), it is going to be set to 0",
    config_.enable_button.value_to_string().c_str());

  // Set the enable_button to 0
  if (config_.enable_button.get_value<int>() < 0) {
    this->set_parameters({rclcpp::Parameter("enable_button", 0)});
  }

  // Verify the configuration the enable_high_button
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.enable_high_speed.get_value<int>() < 0,
    "Enable high speed button set wrong value (%s), it is going to be set to 1",
    config_.enable_high_speed.value_to_string().c_str());

  // Set the enable_high_button to 1
  if (config_.enable_high_speed.get_value<int>() < 0) {
    this->set_parameters({rclcpp::Parameter("enable_high_speed", 1)});
  }

  // Verify publish_stamped_twist
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.publish_stamped_twist.get_value<bool>() == true,
    "Publish Stamped Twist: %s", config_.publish_stamped_twist.value_to_string().c_str());

  // Verify debug parameter
  RCLCPP_INFO_EXPRESSION(
    this->get_logger(), config_.debug.get_value<bool>() == true, "Debug Mode: %s",
    config_.debug.value_to_string().c_str());

  // Get the value of the map type parameters (linear axis)
  this->get_parameters("linear_axis", config_.linear_axis);
  std::vector<std::string> keys = {"x", "y", "z"};
  for (const auto & k : keys) {
    if (config_.linear_axis.find(k) != config_.linear_axis.end()) {
      RCLCPP_INFO(
        this->get_logger(), "Verify linear axis value:: %s = %ld", k.c_str(),
        config_.linear_axis[k]);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Verify linear axis value: missing parameter %s", k.c_str());
    }
  }

  // Get the value of the map type parameters (angular axis)
  this->get_parameters("angular_axis", config_.angular_axis);
  for (const auto & k : keys) {
    if (config_.angular_axis.find(k) != config_.angular_axis.end()) {
      RCLCPP_INFO(
        this->get_logger(), "Verify angular axis value:: %s = %ld", k.c_str(),
        config_.angular_axis[k]);
    } else {
      RCLCPP_ERROR(
        this->get_logger(), "Verify angular axis value: missing parameter %s", k.c_str());
    }
  }

  // Setup the teleop twist publisher
  cmd_vel_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(config_.topic_name.as_string(), 10);

  //TODO: Make sure this function setup right
  // Setup the Joystick subscriber
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    config_.Subscription_name.as_string(), 10, RobotoneTeleopTwist::JoyCallBack);
}

/**
 * @brief Destroy the Robotone Teleop Twist:: Robotone Teleop Twist object
 * 
 */
RobotoneTeleopTwist::~RobotoneTeleopTwist()
{
  //TODO: Class destructor
}

/**
 * @brief 
 * 
 * @param joy 
 * @param axis_map 
 * @param scale_map 
 * @param fieldname 
 * @return double 
 */
double CalculateVelocity(
  const sensor_msgs::msg::Joy::SharedPtr & joy_msg, const std::map<std::string, int64_t> & axis_map,
  const std::map<std::string, double> & scale_map, const std::string & fieldname)
{
  try {
    return joy_msg->axes.at(axis_map.at(fieldname)) * scale_map.at(fieldname);
  } catch (const std::out_of_range & e) {
    RCLCPP_ERROR(
      rclcpp::get_logger("CalculateVelocity"), "Fieldname '%s' not found in maps.",
      fieldname.c_str());
    return 0.0;
  }
}

/**
 * @brief 
 * 
 * @param joy_msg 
 * @param is_msg_valid 
 */
void RobotoneTeleopTwist::PubCmdVelMsg(
  const sensor_msgs::msg::Joy::SharedPtr & joy_msg, const bool is_msg_valid)
{
  auto cmd_vel_msg = std::make_unique<geometry_msgs::msg::Twist>();
  const auto & linear_scale = config_.enable_high_speed.get_value<bool>()
                                ? config_.linear_high_speed_scale
                                : config_.linear_scale;
  const auto & angular_scale = config_.enable_high_speed.get_value<bool>()
                                 ? config_.angular_high_speed_scale
                                 : config_.angular_scale;

  if (is_msg_valid && joy_msg->buttons[config_.enable_button.get_value<int>()]) {
    // Calculate linear velocities
    cmd_vel_msg->linear.x = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "x");
    cmd_vel_msg->linear.y = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "y");
    cmd_vel_msg->linear.z = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "z");

    // Calculate angular velocities
    cmd_vel_msg->angular.x =
      CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "roll");
    cmd_vel_msg->angular.y =
      CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "pitch");
    cmd_vel_msg->angular.z = CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "yaw");
  } else {
    // Stop the robot if joystick input is invalid
    cmd_vel_msg->linear.x = 0.0;
    cmd_vel_msg->linear.y = 0.0;
    cmd_vel_msg->linear.z = 0.0;
    cmd_vel_msg->angular.x = 0.0;
    cmd_vel_msg->angular.y = 0.0;
    cmd_vel_msg->angular.z = 0.0;
  }

  cmd_vel_pub_->publish(std::move(cmd_vel_msg));
}

/** 
 * @brief 
 * 
 * @param joy_msg 
 */
void RobotoneTeleopTwist::JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr & joy_msg)
{
  bool is_msg_valid =
    (joy_msg->buttons.size() > static_cast<size_t>(config_.enable_button.get_value<int>()) &&
     joy_msg->buttons[config_.enable_button.get_value<int>()]);

  if (!is_msg_valid) {
    RCLCPP_WARN(rclcpp::get_logger("JoyCallBack"), "Invalid joystick message received.");
  }

  PubCmdVelMsg(joy_msg, is_msg_valid);
}