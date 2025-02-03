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
 * @version 0.0.1
 * @date 2025-01-16
 * @note No notes add by developer
 * @brief
 *
 */
//TODO: Finish documentation
#ifndef ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
#define ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_

#include <geometry_msgs/msg/twist.hpp>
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
   * @param name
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
    rclcpp::Parameter topic_name;         ///< Name of the topic to publish command velocity data.
    rclcpp::Parameter subscription_name;  ///< Nome of the topic to subscribe joy data.
    rclcpp::Parameter debug;              ///< Debug flag.
    rclcpp::Parameter enable_button;      ///< Joystick button to allow movement
    rclcpp::Parameter enable_high_speed_button;  ///< Joystick button to allow high speed movement
    rclcpp::Parameter publish_stamped_twist;     ///< Publish geometry_msgs/msg/TwistStamped for
                                                 ///< command velocity messages
    rclcpp::Parameter frame_name;                ///< Frame name used for the header of
                                                 ///< TwistStamped messages.
    std::map<std::string, int64_t> linear_axis;
    std::map<std::string, int64_t> angular_axis;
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

  //TODO: We need to create a method to provide msg_twist_stamped
  //TODO: We need to create a method to change parameter on runtime
protected:
  /**
   * @brief
   *
   * @param joy
   * @return double
   */
  double CalculateVelocity(
    const sensor_msgs::msg::Joy::SharedPtr joy_msg, const std::map<std::string, int64_t> & axis_map,
    const std::map<std::string, double> & scale_map, const std::string & fieldname);

  /**
   * @brief
   *
   * @param joy
   */
  void JoyCallBack(const sensor_msgs::msg::Joy::SharedPtr joy_msg);

  /**
   * @brief
   *
   * @param which_map
   */
  void PubCmdVelMsg(const sensor_msgs::msg::Joy::SharedPtr & joy_msg, const bool in_msg_valid);

  /**
   * @brief
   *
   * @param joy
   * @param which_map
   * @param cmd_vel_msg
   */
  void FillCmdVelMsg(
    const sensor_msgs::msg::Joy::SharedPtr & joy, const std::string & which_map,
    geometry_msgs::msg::Twist * cmd_vel_msg);

  /**
   * @brief 
   * 
   */
  void TopicMonitor();

private:
  rclcpp::TimerBase::SharedPtr update_timer_;

  std::mutex data_mutex_;

  //TODO: Setup dynamic parameters change
  OnSetParametersCallbackHandle::SharedPtr callback_handle_;

  //Define cmd vel publisher
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  // Define joy subscriber
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  Config config_;  //< Configuration object to store parameters.
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
