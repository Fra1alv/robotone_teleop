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
 * @file robotone_teleop_twist.hpp
 * @version 0.1.0
 * @date 2026-07-09
 * @note clean and optimized
 * @brief This header defines the ROS 2 node RobotoneTeleopTwist. It turns gamepad messages
 * (sensor_msgs::msg::Joy) into velocity commands (geometry_msgs::msg::Twist or TwistStamped):
 * one axis drives, one turns, an enable button must be held, and a second button switches to
 * the high speed. Without gamepad messages it sends stop commands.
 *
 */


#ifndef ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST_HPP_
#define ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST_HPP_

#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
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
 * @brief Turns gamepad messages into velocity commands.
 *
 * Every gamepad message gives one command. While no message arrives for half a second, a
 * timer sends stop commands instead, so that the robot never keeps an old command.
 */
class RobotoneTeleopTwist : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new Robotone Teleop Twist object
   *
   * @param name Name of ROS2 node
   * @throws std::invalid_argument when a setting makes no sense.
   */
  explicit RobotoneTeleopTwist(const std::string & name);

  /**
   * @brief Destroy the Robotone Teleop Twist object
   *
   * @param none
   */
  ~RobotoneTeleopTwist();

public:
  struct Config
  {
    std::string topic_name;           ///< Name of the topic to publish teleop twist data.
    std::string subscription_name;    ///< Name of the topic to subscribe.
    bool debug;                       ///< Print the settings at start and the publishers.
    int enable_button;                ///< Button that must be held to drive.
    int enable_high_speed_button;     ///< Button for the high speed; -1: there is none.
    bool publish_stamped_twist;       ///< TwistStamped (true) or Twist (false).
    int linear_axis;                  ///< Gamepad axis for driving forward and back.
    int angular_axis;                 ///< Gamepad axis for turning.
    double linear_scale;              ///< m/s at full stick.
    double linear_high_speed_scale;   ///< m/s at full stick with the high speed button.
    double angular_scale;             ///< rad/s at full stick.
    double angular_high_speed_scale;  ///< rad/s at full stick with the high speed button.
  };

public:
  /**
   * @brief Sends a stop command while no gamepad messages arrive.
   *
   * Runs every 200 ms. When the last gamepad message is older than half a second, or none came
   * yet, it publishes a command with zero velocity and warns every few seconds. This covers a
   * joystick node that is not running and one that runs but is silent, e.g. because the gamepad
   * was unplugged with the stick pushed. In debug mode it lists the publishers of the topic.
   */
  void TopicMonitor();

  /**
   * @brief The velocities for one gamepad message. No node needed: plain arithmetic.
   *
   * While the enable button is held, the linear and angular velocity are the values of the two
   * configured axes times the normal or the high speed scale. All velocities are zero when the
   * enable button is not pressed or does not exist on this gamepad. An axis the gamepad does
   * not have gives zero for that velocity.
   *
   * @param joy_msg The gamepad message.
   * @param config The settings.
   * @return The velocities to send.
   */
  static geometry_msgs::msg::Twist ComputeTwist(
    const sensor_msgs::msg::Joy & joy_msg, const Config & config);

  /**
   * @brief Callback function that processes joystick input and publishes velocity commands.
   *
   * @param joy_msg Shared pointer to the received joystick message.
   */
  void JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr joy_msg);

  /**
   * @brief Publish one command, stamped or not as the settings say.
   *
   * @param cmd_vel The velocities to send.
   */
  void PublishCommand(const geometry_msgs::msg::Twist & cmd_vel);

private:
  rclcpp::TimerBase::SharedPtr update_timer_;

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  ///< For the age of the last gamepad message.
  rclcpp::Time last_joy_;                        ///< When the last gamepad message came.
  bool joy_seen_{false};                         ///< A gamepad message came since the start.

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  Config config_;  ///< Configuration object to store parameters.
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST_HPP_
