/**
 * Copyright (C) 2025 A. Freire
 *
 * This file is part of RobotOne
 *
 * RobotOne is free software: you can redistribute it and/or modify it under the terms of the GNU
 * General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 *
 * RobotOne is distributed in the hope that it will be useful but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with RobotOne. If not,
 * see <http://www.gnu.org/licenses/>.
 *
 * @file robtone_teleop_twist.cpp
 * @version 0.0.1
 * @date 2025-01-16
 * @note No notes added by developer
 * @brief This file implements the `robotone_teleop_twist_node` node, which is responsible for
 * handling joystick input and converting it into velocity commands for the RobotOne robot. It
 * includes the following key functionalities:
 *
 *    1. Parameter Declaration and Initialization: Declares and retrieves parameters such as topic
 *       names, debug mode, button mappings, and scaling factors for linear and angular velocities.
 *
 *    2. Topic Monitoring: Periodically checks for active publishers on the joystick topic and
 *       sends stop commands if none are found.
 *
 *    3. Velocity Calculation: Computes linear and angular velocities based on joystick input,
 *       axis mappings, and scaling factors.
 *
 *    4. Joystick Callback: Processes joystick messages, builds velocity commands, and publishes
 *       them to the appropriate topics.
 *
 *    5. QoS Configuration: Configures Quality of Service (QoS) settings for the joystick
 *       subscription and velocity publishers.
 *
 *    6. Debug Logging: Provides detailed logging for debugging purposes, including parameter
 *       values and active publishers.
 *
 * The file also includes utility methods for velocity calculation and message building, ensuring
 * modularity and reusability.
 */

#include "robotone_teleop/robotone_teleop_twist.hpp"

using namespace robotone::teleop;

RobotoneTeleopTwist::RobotoneTeleopTwist(const std::string & name)
: rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initializing RobotOne - RobotOne Teleop Twist Node ...");

  // Declare the parameters with no value
  this->declare_parameter("topic_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("subscription_name", rclcpp::PARAMETER_STRING);
  this->declare_parameter("debug", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("enable_button", rclcpp::PARAMETER_INTEGER);
  this->declare_parameter("enable_high_speed_button", rclcpp::PARAMETER_INTEGER);
  this->declare_parameter("publish_stamped_twist", rclcpp::PARAMETER_BOOL);
  this->declare_parameter("frame_name", rclcpp::PARAMETER_STRING);

  // For map type parameter we need to declare default values
  this->declare_parameters("linear_axis", default_linear_map);
  this->declare_parameters("angular_axis", default_angular_map);
  this->declare_parameters("linear_scale", scale_default_linear_map);
  this->declare_parameters("linear_high_speed_scale", scale_default_linear_high);
  this->declare_parameters("angular_scale", scale_default_angular);
  this->declare_parameters("angular_high_speed_scale", scale_default_angular_high);

  // Get parameters value
  //  Get the value of "debug"
  if (this->get_parameter("debug", config_.debug)) {
    if (config_.debug.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(), "Debug Mode: %s",
        config_.debug.value_to_string().c_str());
    } else {
      RCLCPP_ERROR_EXPRESSION(
        this->get_logger(),
        config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET,
        "Parameter 'debug' is no set");
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'debug'");
  }

  // Get the value of "topic_name"
  if (this->get_parameter("topic_name", config_.topic_name)) {
    if (config_.topic_name.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(), "Topic name is : %s",
        config_.topic_name.as_string().c_str());
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'topic_name'");
  }

  // Get the value of  "enable_button"
  if (this->get_parameter("enable_button", config_.enable_button)) {
    if (config_.enable_button.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(), "Enable button set to:(%s)",
        config_.enable_button.value_to_string().c_str());
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.enable_button.get_value<int>() < 0,
        "Enable button set wrong value (%s), it is going to be set to 0",
        config_.enable_button.value_to_string().c_str());
      if (config_.enable_button.get_value<int>() < 0) {
        this->set_parameters({rclcpp::Parameter("enable_button", 0)});
        this->get_parameter("enable_button", config_.enable_button);
      }
    } else {
      RCLCPP_ERROR_EXPRESSION(
        this->get_logger(),
        config_.enable_button.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET,
        "Parameter 'enable_button' is not set");
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'enable_button'");
  }

  // Get the value of enable_high_button
  if (this->get_parameter("enable_high_speed_button", config_.enable_high_speed_button)) {
    if (config_.enable_high_speed_button.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(),
        "Enable high speed button is set to: %s",
        config_.enable_high_speed_button.value_to_string().c_str());
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.enable_high_speed_button.get_value<int>() < 0,
        "Enable high speed button set wrong value (%s), it is going to be set to 1",
        config_.enable_high_speed_button.value_to_string().c_str());
      if (config_.enable_high_speed_button.get_value<int>() < 0) {
        this->set_parameters({rclcpp::Parameter("enable_high_speed_button", 1)});
        this->get_parameter("enable_high_speed_button", config_.enable_high_speed_button);
      }
    } else {
      RCLCPP_ERROR_EXPRESSION(
        this->get_logger(),
        config_.enable_high_speed_button.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET,
        "Parameter 'enable_high_speed' is not set");
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'enable_high_speed'");
  }

  // Get the value of publish_stamped_twist
  if (this->get_parameter("publish_stamped_twist", config_.publish_stamped_twist)) {
    if (config_.publish_stamped_twist.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(), "Publish stamped twist is set to: %s",
        config_.publish_stamped_twist.value_to_string().c_str());
    } else if ((config_.publish_stamped_twist.get_type() ==
                rclcpp::ParameterType::PARAMETER_NOT_SET)) {
      RCLCPP_ERROR(this->get_logger(), "Parameter 'publish_stamped_twist' is not set");
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'publish_stamped_twist'");
  }

  // Get the value of the map type parameters (linear axis)
  if (this->get_parameters("linear_axis", config_.linear_axis)) {
    std::vector<std::string> keys = {"x", "y", "z"};
    for (const auto & k : keys) {
      if (config_.linear_axis.find(k) != config_.linear_axis.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(), "Linear axis value: %s = %ld",
          k.c_str(), config_.linear_axis[k]);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Linear axis value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'linear axis'");
  }

  // Get the value of the map type parameters (angular axis)
  if (this->get_parameters("angular_axis", config_.angular_axis)) {
    std::vector<std::string> keys = {"yaw", "pitch", "roll"};
    for (const auto & k : keys) {
      if (config_.angular_axis.find(k) != config_.angular_axis.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(), "Angular axis value: %s = %ld",
          k.c_str(), config_.angular_axis[k]);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Angular axis value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'angular_axis'");
  }

  // Get the value of the map type parameters (linear_scale)
  if (this->get_parameters("linear_scale", config_.linear_scale)) {
    std::vector<std::string> keys = {"x", "y", "z"};
    for (const auto & k : keys) {
      if (config_.linear_scale.find(k) != config_.linear_scale.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(), "Linear scale value: %s = %.2f",
          k.c_str(), config_.linear_scale[k]);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Linear scale value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'linear_scale'");
  }

  // Get the value of the map type parameters (scale_linear_high)
  if (this->get_parameters("linear_high_speed_scale", config_.linear_high_speed_scale)) {
    std::vector<std::string> keys = {"x", "y", "z"};
    for (const auto & k : keys) {
      if (config_.linear_high_speed_scale.find(k) != config_.linear_high_speed_scale.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(),
          "Linear scale high speed value: %s = %.2f", k.c_str(),
          config_.linear_high_speed_scale[k]);
      } else {
        RCLCPP_ERROR(
          this->get_logger(), "Linear high speed scale value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'linear_high_speed_scale'");
  }

  // Get the value of the map type parameters (angular_scale)
  if (this->get_parameters("angular_scale", config_.angular_scale)) {
    std::vector<std::string> keys = {"yaw", "pitch", "roll"};
    for (const auto & k : keys) {
      if (config_.angular_scale.find(k) != config_.angular_scale.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(), "Angular scale value: %s = %.2f",
          k.c_str(), config_.angular_scale[k]);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Angular scale value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'angular_scale'");
  }

  // Get the value of the map type parameters (angular_high_speed_scale)
  if (this->get_parameters("angular_high_speed_scale", config_.angular_high_speed_scale)) {
    std::vector<std::string> keys = {"yaw", "pitch", "roll"};
    for (const auto & k : keys) {
      if (config_.angular_high_speed_scale.find(k) != config_.angular_high_speed_scale.end()) {
        RCLCPP_INFO_EXPRESSION(
          this->get_logger(), config_.debug.get_value<bool>(),
          "Angular scale high speed value: %s = %.2f", k.c_str(),
          config_.angular_high_speed_scale[k]);
      } else {
        RCLCPP_ERROR(
          this->get_logger(), "Angular scale high speed value: missing parameter %s", k.c_str());
      }
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'angular_high_speed_scale'");
  }

  // Get the value of the subscription name
  if (this->get_parameter("subscription_name", config_.subscription_name)) {
    if (config_.subscription_name.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      RCLCPP_INFO_EXPRESSION(
        this->get_logger(), config_.debug.get_value<bool>(), "Subscription name is: %s",
        config_.subscription_name.value_to_string().c_str());
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to get parameter 'subscription_name'");
  }

  // Setup the teleop twist publisher
  if (this->get_parameter("publish_stamped_twist", config_.publish_stamped_twist)) {
    cmd_vel_stamped_pub_ =
      this->create_publisher<geometry_msgs::msg::TwistStamped>(config_.topic_name.as_string(), 10);
  } else {
    cmd_vel_pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(config_.topic_name.as_string(), 10);
  }

  // Create QoS Profile for Subscription
  rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
  qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

  // Setup the Joystick subscriber
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    config_.subscription_name.as_string(), qos_profile,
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
  RCLCPP_INFO(this->get_logger(), "Node %s shutdown", this->get_name());
}

/**
 * @brief Monitors the specified topic for active publishers and sends a stop command if none are
 * found.
 */
void RobotoneTeleopTwist::TopicMonitor()
{
  const auto publishers_info =
    this->get_publishers_info_by_topic(config_.subscription_name.as_string());

  auto cmd_stop_msg = std::make_unique<geometry_msgs::msg::Twist>();

  if (publishers_info.empty()) {
    RCLCPP_WARN(this->get_logger(), "No active publishers on the '%s' topic!", "robotone_joystick");
    cmd_vel_pub_->publish(std::move(cmd_stop_msg));
  } else {
    RCLCPP_INFO_EXPRESSION(
      this->get_logger(), config_.debug.get_value<bool>(),
      "Found %ld active publisher(s) on the topic %s", publishers_info.size(),
      config_.topic_name.as_string().c_str());
    if (config_.debug.get_value<bool>()) {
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
      static_cast<size_t>(config_.enable_high_speed_button.get_value<int>()) ||
    joy_msg->buttons.size() > static_cast<size_t>(config_.enable_button.get_value<int>())) {
    linear_scale = joy_msg->buttons[config_.enable_high_speed_button.get_value<int>()]
                     ? config_.linear_high_speed_scale
                     : config_.linear_scale;
    angular_scale = joy_msg->buttons[config_.enable_high_speed_button.get_value<int>()]
                      ? config_.angular_high_speed_scale
                      : config_.angular_scale;
  } else {
    linear_scale = config_.linear_scale;
    angular_scale = config_.angular_scale;
  }

  // Calculate velocities if the joystick message is valid and the enable button is pressed
  if (is_msg_valid && joy_msg->buttons[config_.enable_button.get_value<int>()]) {
    // Calculate linear velocities
    cmd_vel_msg.linear.x = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "x");
    //cmd_vel_msg.linear.y = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "y");
    //cmd_vel_msg.linear.z = CalculateVelocity(joy_msg, config_.linear_axis, linear_scale, "z");

    // Calculate angular velocities
    //cmd_vel_msg.angular.x = CalculateVelocity(joy_msg, config_.angular_axis, angular_scale, "roll");
    //cmd_vel_msg.angular.y =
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
    (joy_msg->buttons.size() > static_cast<size_t>(config_.enable_button.get_value<int>()));

  std::lock_guard<std::mutex> lock(data_mutex_);
  if (config_.publish_stamped_twist.get_value<bool>()) {
    auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();

    cmd_vel_stamped_msg->header.stamp = this->now();
    cmd_vel_stamped_msg->header.frame_id = config_.frame_name.get_value<std::string>();
    cmd_vel_stamped_msg->twist = BuildCmdVelMsg(joy_msg, is_msg_valid);
    cmd_vel_stamped_pub_->publish(std::move(cmd_vel_stamped_msg));
  } else {
    auto cmd_vel_msg = std::make_unique<geometry_msgs::msg::Twist>();

    *cmd_vel_msg = BuildCmdVelMsg(joy_msg, is_msg_valid);
    cmd_vel_pub_->publish(std::move(cmd_vel_msg));
  }
}
