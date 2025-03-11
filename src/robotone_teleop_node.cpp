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
 * along with RobotOne.  If not, see <http://www.gnu.org/licenses/>.
 *
 * @file rootone_teleop_node.cpp
 * @version 0.0.1
 * @date 2025-01-16
 * @note No notes add by developer
 * @brief //TODO Comment the function
 *
 */
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robotone_teleop/robotone_teleop_twist.hpp"

int main(int argc, char * argv[])
{
  // Initialization
  rclcpp::init(argc, argv);

  //TODO Verify if we really need multi thread
  // std::shared_ptr<rclcpp::Executor> executor =
  //   std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 3);

  // Create Teleop node
  auto teleop_twist_node =
    std::make_shared<robotone::teleop::RobotoneTeleopTwist>("robotone_teleop_twist_node");

  // Run node
  executor->add_node(teleop_twist_node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}
