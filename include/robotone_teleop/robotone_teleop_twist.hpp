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
 * along with RobotOne. If not, see <http://www.gnu.org/licenses/>.
 *
 * @file robtone_teleop_twist.hpp
 * @version 0.1.0
 * @date 2026-07-09
 * @note clean and optimized
 * @brief This class facilitates the conversion of joystick input (sensor_msgs::msg::Joy) into
 * velocity commands (geometry_msgs::msg::Twist or TwistStamped) for controlling a robot. It
 * includes methods for calculating velocities, processing joystick input, and monitoring topics, as
 * well as configuration structures for mapping joystick axes and scaling factors.
 *
 */

#ifndef ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
#define ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

/**
 * @defgroup teleop_methods Teleop Methods
 * @brief Group for teleop-related methods
 *
 */
namespace robotone
{
namespace teleop
{
/**
 * @brief Class to implement of a joy message to velocity message
 *
 */
class RobotoneTeleopTwist : public rclcpp::Node

{
public:
  /**
   * @brief Construct a new Robotone Teleop Twist object
   *
   * @param name Name of ROS2 node
   */
  RobotoneTeleopTwist(const std::string & name);

  /**
   * @brief Destroy the Robotone Teleop Twist object
   *
   * @param none
   */
  ~RobotoneTeleopTwist();

public:
  struct Config
  {
    std::string topic_name;         ///< Name of the topic to publish teleop twist data.
    std::string subscription_name;  ///< Name of the topic to subscribe.
    bool debug;                     ///< Debug flag.
    int enable_button;              ///< enable button ID.
    int enable_high_speed_button;   ///< enable high speed button ID.
    bool publish_stamped_twist;     ///< flag to enable stamped twist message.
    std::string frame_name;         ///< Reference frame name for TwistStamped messages.
    std::map<std::string, int64_t>
    linear_axis;                    ///< Mapping of linear movement axes to joystick axes.
    std::map<std::string, int64_t>
    angular_axis;                   ///< Mapping of angular movement axes to joystick axes.
    std::map<std::string, double> linear_scale;
    std::map<std::string, double> linear_high_speed_scale;
    std::map<std::string, double> angular_scale;
    std::map<std::string, double> angular_high_speed_scale;
  };

private:
  const std::map<std::string, int64_t> default_linear_map{
    {"x", 5L},
    {"y", -1L},
    {"z", -1L},
  };

  const std::map<std::string, int64_t> default_angular_map{
    {"yaw", 2L},
    {"pitch", -1L},
    {"roll", -1L},
  };

  const std::map<std::string, double> scale_default_linear_map{
    {"x", 1.0},
    {"y", 0.0},
    {"z", 0.0},
  };

  const std::map<std::string, double> scale_default_linear_high{
    {"x", 0.5},
    {"y", 0.0},
    {"z", 0.0},
  };

  const std::map<std::string, double> scale_default_angular{
    {"yaw", 0.5},
    {"pitch", 0.0},
    {"roll", 0.0},
  };

  const std::map<std::string, double> scale_default_angular_high{
    {"yaw", 1.0},
    {"pitch", 0.0},
    {"roll", 0.0},
  };

public:
  /**
   * @brief Monitors the specified topic for active publishers and sends a stop command if none are
   * found.
   *
   * This method checks if there are any active publishers on the topic specified by the
   * `config_.subscription_name`.
   * If no publishers are found, it publishes a stop command (`Twist` message with zero velocity).
   * If there are active publishers, it logs the number of publishers found and,if debug mode is
   * enabled,logs additional information about the publisher nodes and their message types.
   */
  void TopicMonitor();

  /**
   * @brief Calculate the velocity for a specific axis based on joystick input.
   *
   * @param joy_msg
   * @param axis_map
   * @param scale_map
   * @param fieldname
   * @return double
   */
  double CalculateVelocity(
    const sensor_msgs::msg::Joy::SharedPtr joy_msg, const std::map<std::string, int64_t> & axis_map,
    const std::map<std::string, double> & scale_map, const std::string & fieldname);

  /**
   * @brief Callback function that processes joystick input and publishes velocity commands.
   *
   * It checks if the enable button index is within bounds and, if configured, determines whether
   * to publish a stamped or unstamped Twist message based on the joystick input.
   *
   * @param joy_msg Shared pointer to the received joystick message.
   */
  void JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr joy_msg);

  /**
   * @brief Builds a Twist message based on the joystick input.
   *
   * This method generates a `geometry_msgs::msg::Twist` message by calculating linear
   * and angular velocities from the joystick input (`sensor_msgs::msg::Joy`). It also
   * adjusts the scaling factors for the velocities based on joystick button presses
   * (e.g., high speed button). If the joystick message is invalid or the enable button
   * is not pressed, it sets all velocities to zero, effectively stopping the robot.
   *
   * @param joy_msg Shared pointer to the received joystick message.
   *
   * @param is_msg_valid A flag indicating whether the joystick message is valid.
   *
   * @return A `geometry_msgs::msg::Twist` message with calculated linear and angular velocities.
   */
  geometry_msgs::msg::Twist BuildCmdVelMsg(
    const sensor_msgs::msg::Joy::SharedPtr & joy_msg, const bool in_msg_valid);

private:
  rclcpp::TimerBase::SharedPtr update_timer_;

  std::mutex data_mutex_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  Config config_;  //< Configuration object to store parameters.
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
