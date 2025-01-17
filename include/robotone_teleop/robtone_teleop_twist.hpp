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
 * @file robtone_teleop_twist.hpp
 * @version 0.0.1
 * @date 2025-01-16
 * @note No notes add by developer
 * @brief
 *
 */

#ifndef ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
#define ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_

#include <rclcpp/rclcpp.hpp>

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
    rclcpp::Parameter topic_name;             ///< Name of the topic to publish joystick data.
    rclcpp::Parameter debug;                  ///< Debug flag.
    rclcpp::Parameter has_enable_button;      ///< whater it has the enable button
                                              ///< for allowing movement
    rclcpp::Parameter enable_button;          ///< Joystick button to allow movement
    rclcpp::Parameter enable_high_speed;      ///< Joystick button to allow high speed movement
    rclcpp::Parameter publish_stamped_twist;  ///< Publish geometry_msgs/msg/TwistStamped for
                                              ///< command velocity messages
    rclcpp::Parameter frame_name;             ///< Frame name used for the header of
                                              ///< TwistStamped messages.
    rclcpp::Parameter axis_linear;
    rclcpp::Parameter axis_angular;
    rclcpp::Parameter linear_scale;
    rclcpp::Parameter leaner_high_speed_scale;
    rclcpp::Parameter angular_scale;
    rclcpp::Parameter angular_high_speed_scale;
  };

private:
  std::map<std::string, int64_t> default_linear_map{
    {"x", 5L},
    {"y", -1L},
    {"z", -1L},
  };

  std::map<std::string, int64_t> default_angular_map{
    {"yaw", 2L},
    {"pitch", -1L},
    {"roll", -1L},
  };

  std::map<std::string, int64_t> scale_default_linear_map{
    {"x", 1.0},
    {"y", 0.0},
    {"z", 0.0},
  };

  std::map<std::string, int64_t> scale_default_linear_high{
    {"x", 0.5},
    {"y", 0.0},
    {"z", 0.0},
  };

  std::map<std::string, int64_t> scale_default_angular{
    {"yaw", 0.5},
    {"pitch", 0.0},
    {"roll", 0.0},
  };

  std::map<std::string, int64_t> scale_default_angular_high{
    {"x", 1.0},
    {"y", 0.0},
    {"z", 0.0},
  };

  OnSetParametersCallbackHandle::SharedPtr callback_handle;

  Config config_;  //< Configuration object to store parameters.
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
