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
 * @version 0.1.0
 * @date 2026-07-09
 * @note clean and optimized
 * @brief Implementation of the RobotoneTeleopTwist ROS 2 node for joystick teleoperation.
 * This node translates raw joystick inputs (sensor_msgs/msg/Joy) into scaled
 * velocity commands (geometry_msgs/msg/Twist or TwistStamped). It features
 * configurable axis mappings, multi-speed scaling via button modifiers, a
 * deadman switch, and a watchdog timer to halt the robot if the joy topic disconnects.
 *
 */

#include "robotone_teleop/robotone_teleop_twist.hpp"

using namespace robotone::teleop;

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
: rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Twist Node ...");

  try {
    config_.topic_name = this->declare_parameter<std::string>("topic_name", "cmd_vel");
    config_.subscription_name = this->declare_parameter<std::string>("subscription_name",
      "robotone_joystick");
    config_.debug = this->declare_parameter<bool>("debug", false);
    config_.enable_button = this->declare_parameter<int>("enable_button", 0);
    config_.enable_high_speed_button = this->declare_parameter<int>("enable_high_speed_button", 1);
    config_.publish_stamped_twist = this->declare_parameter<bool>("publish_stamped_twist", false);
    config_.frame_name = this->declare_parameter<std::string>("frame_name", "base_link");

    for (const auto & [key, value] : default_linear_map) {
      config_.linear_axis[key] = this->declare_parameter<int64_t>("linear_axis." + key, value);
    }
    for (const auto & [key, value] : default_angular_map) {
      config_.angular_axis[key] = this->declare_parameter<int64_t>("angular_axis." + key, value);
    }
    for (const auto & [key, value] : scale_default_linear_map) {
      config_.linear_scale[key] = this->declare_parameter<double>("linear_scale." + key, value);
    }
    for (const auto & [key, value] : scale_default_linear_high) {
      config_.linear_high_speed_scale[key] =
        this->declare_parameter<double>("linear_high_speed_scale." + key, value);
    }
    for (const auto & [key, value] : scale_default_angular) {
      config_.angular_scale[key] = this->declare_parameter<double>("angular_scale." + key, value);
    }
    for (const auto & [key, value] : scale_default_angular_high) {
      config_.angular_high_speed_scale[key] =
        this->declare_parameter<double>("angular_high_speed_scale." + key, value);
    }

  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & e) {
    RCLCPP_ERROR(this->get_logger(), "Parameter already declared: %s", e.what());
    throw;  // Rethrow the exception to indicate failure in parameter declaration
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
    RCLCPP_INFO(this->get_logger(), "Frame name: %s", config_.frame_name.c_str());
  }

  // Create QoS Profile for Subscription
  rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
  qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

  // Setup the teleop twist publisher
  if (this->get_parameter("publish_stamped_twist", config_.publish_stamped_twist)) {
    cmd_vel_stamped_pub_ =
      this->create_publisher<geometry_msgs::msg::TwistStamped>(config_.topic_name, 10);
  } else {
    cmd_vel_pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(config_.topic_name, 10);
  }

  // Setup the Joystick subscriber
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    config_.subscription_name, qos_profile,
    std::bind(&RobotoneTeleopTwist::JoyCallBack, this, std::placeholders::_1));

  // Timer to periodically check the topic for active publishers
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
  RCLCPP_INFO(this->get_logger(), "Node %s is shuntdown", this->get_name());
}

/**
 * @brief Monitors the specified topic for active publishers and sends a stop command if none are
 * found.
 */
void RobotoneTeleopTwist::TopicMonitor()
{
  const auto publishers_info =
    this->get_publishers_info_by_topic(config_.subscription_name);

  auto cmd_stop_msg = std::make_unique<geometry_msgs::msg::Twist>();

  if (publishers_info.empty()) {
    RCLCPP_WARN(this->get_logger(), "No active publishers on the '%s' topic!",
      config_.subscription_name.c_str());
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (config_.publish_stamped_twist) {
      auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();

      cmd_vel_stamped_msg->header.stamp = this->now();
      cmd_vel_stamped_msg->header.frame_id = config_.frame_name.c_str();
      cmd_vel_stamped_pub_->publish(std::move(cmd_vel_stamped_msg));
    } else {
      auto cmd_vel_msg = std::make_unique<geometry_msgs::msg::Twist>();
      cmd_vel_pub_->publish(std::move(cmd_vel_msg));
    }
  } else {
    if (config_.debug) {
      RCLCPP_INFO(this->get_logger(), "Found %ld active publisher(s) on the topic %s",
        publishers_info.size(), config_.subscription_name.c_str());

      for (const auto & info : publishers_info) {
        RCLCPP_INFO(
          this->get_logger(), "Publisher: Node='%s', Topic Type='%s'", info.node_name().c_str(),
          info.topic_type().c_str());
      }
    }
  }
}

/**
 * @brief Calculate the velocity for a specific axis based on joystick input.
 *
 * @param joy_msg The joystick message containing the input data.
 * @param axis_map A map of axis names to their corresponding indices in the joystick message.
 * @param scale_map A map of axis names to their corresponding scale factors.
 * @param fieldname The name of the axis for which to calculate the velocity.
 * @return The calculated velocity for the specified axis.
 */
double RobotoneTeleopTwist::CalculateVelocity(
  const sensor_msgs::msg::Joy::SharedPtr joy_msg, const std::map<std::string, int64_t> & axis_map,
  const std::map<std::string, double> & scale_map, const std::string & fieldname)
{
  auto axis_it = axis_map.find(fieldname);
  if (axis_it == axis_map.end() || axis_it->second < 0) {
    RCLCPP_ERROR(
      this->get_logger(), "CalculateVelocity: Axis '%s' not found or invalid.", fieldname.c_str());
    return 0.0;
  }

  auto scale_it = scale_map.find(fieldname);
  if (scale_it == scale_map.end()) {
    RCLCPP_ERROR(
      this->get_logger(), "CalculateVelocity: Scale factor for '%s' not found.", fieldname.c_str());
    return 0.0;
  }

  try {
    return joy_msg->axes.at(axis_it->second) * scale_map.at(fieldname);
  } catch (const std::out_of_range & e) {
    RCLCPP_ERROR(
      this->get_logger(), "CalculateVelocity: Fieldname '%s' not found in maps.",
      fieldname.c_str());
    return 0.0;
  }
}

/**
 * @brief Builds a Twist message based on the joystick input.
 *
 * @param joy_msg A shared pointer to the incoming joystick message containing button
 *                states and axis values.
 * @param is_msg_valid A flag indicating whether the joystick message is valid.
 *
 * @return A `geometry_msgs::msg::Twist` message with calculated linear and angular velocities.
 */
geometry_msgs::msg::Twist RobotoneTeleopTwist::BuildCmdVelMsg(
  const sensor_msgs::msg::Joy::SharedPtr & joy_msg, const bool is_msg_valid)
{
  geometry_msgs::msg::Twist cmd_vel_msg;

  // Initialize scale maps with default values
  std::map<std::string, double> linear_scale{
    {"x", 0.0},
    {"y", 0.0},
    {"z", 0.0},
  };
  std::map<std::string, double> angular_scale{
    {"yaw", 0.5},
    {"pitch", 0.0},
    {"roll", 0.0},
  };

  // Determine the scale maps based on the joystick buttons
  if (
    joy_msg->buttons.size() >
    static_cast<size_t>(config_.enable_high_speed_button) ||
    joy_msg->buttons.size() > static_cast<size_t>(config_.enable_button))
  {
    linear_scale = joy_msg->buttons[config_.enable_high_speed_button] ?
      config_.linear_high_speed_scale :
      config_.linear_scale;
    angular_scale = joy_msg->buttons[config_.enable_high_speed_button] ?
      config_.angular_high_speed_scale :
      config_.angular_scale;
  } else {
    linear_scale = config_.linear_scale;
    angular_scale = config_.angular_scale;
  }

  // Calculate velocities if the joystick message is valid and the enable button is pressed
  if (is_msg_valid && joy_msg->buttons[config_.enable_button]) {
    // Calculate linear velocities
    cmd_vel_msg.linear.x = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "x");
    // cmd_vel_msg.linear.y = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "y");
    // cmd_vel_msg.linear.z = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "z");

    // Calculate angular velocities
    // cmd_vel_msg.angular.x = CalculateVelocity(joy_msg, config_.angular_axis, angular_scale,
    // "roll"); cmd_vel_msg.angular.y =
    // CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "pitch");
    cmd_vel_msg.angular.z = CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "yaw");
  } else {
    // Stop the robot if joystick input is invalid
    cmd_vel_msg.linear.x = 0.0;
    cmd_vel_msg.linear.y = 0.0;
    cmd_vel_msg.linear.z = 0.0;
    cmd_vel_msg.angular.x = 0.0;
    cmd_vel_msg.angular.y = 0.0;
    cmd_vel_msg.angular.z = 0.0;
  }

  return cmd_vel_msg;
}

/**
 * @brief Callback function that processes joystick input and publishes velocity commands.
 * @param joy_msg Shared pointer to the received joystick message.
 */

void RobotoneTeleopTwist::JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr joy_msg)
{
  bool is_msg_valid =
    (joy_msg->buttons.size() > static_cast<size_t>(config_.enable_button));

  std::lock_guard<std::mutex> lock(data_mutex_);
  if (config_.publish_stamped_twist) {
    auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();

    cmd_vel_stamped_msg->header.stamp = this->now();
    cmd_vel_stamped_msg->header.frame_id = config_.frame_name.c_str();
    cmd_vel_stamped_msg->twist = BuildCmdVelMsg(joy_msg, is_msg_valid);
    cmd_vel_stamped_pub_->publish(std::move(cmd_vel_stamped_msg));
  } else {
    auto cmd_vel_msg = std::make_unique<geometry_msgs::msg::Twist>();

    *cmd_vel_msg = BuildCmdVelMsg(joy_msg, is_msg_valid);
    cmd_vel_pub_->publish(std::move(cmd_vel_msg));
  }
}
