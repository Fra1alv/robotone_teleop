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
 * @file robotone_teleop_twist.cpp
 * @version 0.1.0
 * @date 2026-07-09
 * @note clean and optimized
 * @brief Implementation of the RobotoneTeleopTwist ROS 2 node for joystick teleoperation.
 * This node translates raw joystick inputs (sensor_msgs/msg/Joy) into scaled
 * velocity commands (geometry_msgs/msg/Twist or TwistStamped). It features
 * configurable axis mappings, a second speed on a button, an enable button that
 * must be held, and a timer that sends stop while no gamepad messages arrive.
 *
 */


#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "robotone_teleop/robotone_teleop_twist.hpp"

using robotone::teleop::RobotoneTeleopTwist;

namespace
{
constexpr double kJoyTimeout = 0.5;  // s without a gamepad message: send stop
constexpr int kLogPeriodMs = 5000;   // The same warning at most this often

// The velocities are those of the robot's body, as floor_test and get_free write them too
constexpr char kCommandFrame[] = "base_link";
}  // namespace

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
: rclcpp::Node(name)
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Twist Node ...");

  // Settings, normally from a file. The defaults are the Xbox gamepad layout of the settings
  // files (left stick, X to enable, A for the high speed) with the slow speeds of the real robot.
  config_.topic_name = this->declare_parameter<std::string>("topic_name", "cmd_vel");
  config_.subscription_name =
    this->declare_parameter<std::string>("subscription_name", "/robotone_joystick");
  config_.debug = this->declare_parameter<bool>("debug", false);
  config_.enable_button = this->declare_parameter<int>("enable_button", 2);
  config_.enable_high_speed_button = this->declare_parameter<int>("enable_high_speed_button", 0);
  config_.publish_stamped_twist = this->declare_parameter<bool>("publish_stamped_twist", true);
  config_.linear_axis = this->declare_parameter<int>("linear_axis.x", 1);
  config_.angular_axis = this->declare_parameter<int>("angular_axis.yaw", 0);
  config_.linear_scale = this->declare_parameter<double>("linear_scale.x", 0.18);
  config_.linear_high_speed_scale =
    this->declare_parameter<double>("linear_high_speed_scale.x", 0.35);
  config_.angular_scale = this->declare_parameter<double>("angular_scale.yaw", 0.35);
  config_.angular_high_speed_scale =
    this->declare_parameter<double>("angular_high_speed_scale.yaw", 0.8);

  // A wrong setting stops the node here, with its name, instead of doing harm later
  if (config_.topic_name.empty()) {
    throw std::invalid_argument("Setting 'topic_name' is empty");
  }
  if (config_.subscription_name.empty()) {
    throw std::invalid_argument("Setting 'subscription_name' is empty");
  }
  if (config_.enable_button < 0) {
    throw std::invalid_argument(
            "Setting 'enable_button' must be 0 or more: without it the robot never drives");
  }
  if (config_.enable_high_speed_button < -1) {
    throw std::invalid_argument(
            "Setting 'enable_high_speed_button' must be a button number, or -1 for none");
  }
  if (config_.enable_high_speed_button == config_.enable_button) {
    throw std::invalid_argument(
            "Settings 'enable_button' and 'enable_high_speed_button' are the same button: "
            "the normal speed could never be used");
  }
  if (config_.linear_axis < 0) {
    throw std::invalid_argument("Setting 'linear_axis.x' must be 0 or more");
  }
  if (config_.angular_axis < 0) {
    throw std::invalid_argument("Setting 'angular_axis.yaw' must be 0 or more");
  }
  const std::pair<const char *, double> scales[] = {
    {"linear_scale.x", config_.linear_scale},
    {"linear_high_speed_scale.x", config_.linear_high_speed_scale},
    {"angular_scale.yaw", config_.angular_scale},
    {"angular_high_speed_scale.yaw", config_.angular_high_speed_scale}};
  for (const auto & [setting, value] : scales) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(std::string("Setting '") + setting + "' is not a number");
    }
  }

  if (config_.debug) {
    RCLCPP_INFO(this->get_logger(), "Debug mode is enabled.");
    RCLCPP_INFO(this->get_logger(), "Topic name: %s", config_.topic_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Subscription name: %s", config_.subscription_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Enable button index: %d", config_.enable_button);
    RCLCPP_INFO(this->get_logger(), "Enable high-speed button index: %d",
      config_.enable_high_speed_button);
    RCLCPP_INFO(this->get_logger(), "Publish stamped twist: %s",
      config_.publish_stamped_twist ? "true" : "false");
  }

  // Setup the teleop twist publisher
  if (config_.publish_stamped_twist) {
    cmd_vel_stamped_pub_ =
      this->create_publisher<geometry_msgs::msg::TwistStamped>(config_.topic_name, 10);
  } else {
    cmd_vel_pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(config_.topic_name, 10);
  }

  // Setup the Joystick subscriber (reliable, volatile: the default)
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    config_.subscription_name, 10,
    std::bind(&RobotoneTeleopTwist::JoyCallBack, this, std::placeholders::_1));

  last_joy_ = steady_clock_.now();

  // Timer to send a stop while no gamepad messages arrive
  update_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(200), std::bind(&RobotoneTeleopTwist::TopicMonitor, this));
  RCLCPP_INFO(this->get_logger(), "Topic Monitor Node Initialized");
}

/**
 * @brief Destroy the Robotone Teleop Twist:: Robotone Teleop Twist object
 *
 */
RobotoneTeleopTwist::~RobotoneTeleopTwist()
{
  RCLCPP_INFO(this->get_logger(), "Node %s is shutdown", this->get_name());
}

/**
 * @brief Publish one command, stamped or not as the settings say.
 */
void RobotoneTeleopTwist::PublishCommand(const geometry_msgs::msg::Twist & cmd_vel)
{
  if (config_.publish_stamped_twist) {
    auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();

    cmd_vel_stamped_msg->header.stamp = this->now();
    cmd_vel_stamped_msg->header.frame_id = kCommandFrame;
    cmd_vel_stamped_msg->twist = cmd_vel;
    cmd_vel_stamped_pub_->publish(std::move(cmd_vel_stamped_msg));
  } else {
    cmd_vel_pub_->publish(cmd_vel);
  }
}

/**
 * @brief Sends a stop command while no gamepad messages arrive.
 */
void RobotoneTeleopTwist::TopicMonitor()
{
  // No message yet, or the last one is too old: whatever was sent last, the robot has to stop
  const bool silent =
    !joy_seen_ || (steady_clock_.now() - last_joy_).seconds() > kJoyTimeout;

  if (!silent && !config_.debug) {
    return;
  }

  const auto publishers_info =
    this->get_publishers_info_by_topic(config_.subscription_name);

  if (silent) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), steady_clock_, kLogPeriodMs,
      "No gamepad messages on '%s' (%zu publisher(s)): sending stop",
      config_.subscription_name.c_str(), publishers_info.size());
    PublishCommand(geometry_msgs::msg::Twist());  // All zero
  } else {
    RCLCPP_INFO(this->get_logger(), "Found %zu active publisher(s) on the topic %s",
      publishers_info.size(), config_.subscription_name.c_str());

    for (const auto & info : publishers_info) {
      RCLCPP_INFO(
        this->get_logger(), "Publisher: Node='%s', Topic Type='%s'", info.node_name().c_str(),
        info.topic_type().c_str());
    }
  }
}

/**
 * @brief The velocities for one gamepad message.
 */
geometry_msgs::msg::Twist RobotoneTeleopTwist::ComputeTwist(
  const sensor_msgs::msg::Joy & joy_msg, const Config & config)
{
  geometry_msgs::msg::Twist cmd_vel_msg;  // All zero: stop

  // A button counts only when it exists on this gamepad and is pressed
  const auto pressed = [&joy_msg](int button) {
      return button >= 0 && static_cast<size_t>(button) < joy_msg.buttons.size() &&
             joy_msg.buttons[button] != 0;
    };

  // An axis the gamepad does not have gives 0
  const auto axis_value = [&joy_msg](int axis) {
      return axis >= 0 && static_cast<size_t>(axis) < joy_msg.axes.size() ?
             static_cast<double>(joy_msg.axes[axis]) : 0.0;
    };

  // Without the enable button the robot stands still
  if (!pressed(config.enable_button)) {
    return cmd_vel_msg;
  }

  const bool high_speed = pressed(config.enable_high_speed_button);

  cmd_vel_msg.linear.x = axis_value(config.linear_axis) *
    (high_speed ? config.linear_high_speed_scale : config.linear_scale);
  cmd_vel_msg.angular.z = axis_value(config.angular_axis) *
    (high_speed ? config.angular_high_speed_scale : config.angular_scale);

  return cmd_vel_msg;
}

/**
 * @brief Callback function that processes joystick input and publishes velocity commands.
 * @param joy_msg Shared pointer to the received joystick message.
 */
void RobotoneTeleopTwist::JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr joy_msg)
{
  last_joy_ = steady_clock_.now();
  joy_seen_ = true;

  // The settings name an axis or the enable button that this gamepad does not have
  const size_t needed_axes =
    static_cast<size_t>(std::max(config_.linear_axis, config_.angular_axis)) + 1;
  if (joy_msg->axes.size() < needed_axes ||
    joy_msg->buttons.size() <= static_cast<size_t>(config_.enable_button))
  {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), steady_clock_, kLogPeriodMs,
      "The gamepad has %zu axes and %zu buttons, but the settings use axis %d and %d and "
      "button %d: the robot does not drive, or only in part",
      joy_msg->axes.size(), joy_msg->buttons.size(), config_.linear_axis, config_.angular_axis,
      config_.enable_button);
  }

  PublishCommand(ComputeTwist(*joy_msg, config_));
}
