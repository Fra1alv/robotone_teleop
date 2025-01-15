/*
 * Created on Tue Jan 14 2025
 *
 * Copyright (C) 2025 Alonso F. Alcantara
 *
 *This file is part of Robotone
 *
 *Robotone is free software: you can redistribute it and/or modify
 *it under the terms of the GNU General Public License as published by
 *the Free Software Foundation, either version 3 of the License, or
 *(at your option) any later version.
 *
 *Robotone is distributed in the hope that it will be useful
 *but WITHOUT ANY WARRANTY; without even the implied warranty of
 *MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *GNU General Public License for more details.
 *
 *You should have received a copy of the GNU General Public License
 *along with [Project Name].  If not, see <http://www.gnu.org/licenses/>.
 *
 */

#ifndef ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
#define ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_

#include <rclcpp/rclcpp.hpp>

namespace robotone
{
namespace teleop
{

class RobotoneTeleopTwist : public rclcpp::Node

{
public:
  RobotoneTeleopTwist(const std::string & name);

  ~RobotoneTeleopTwist();

private:
  OnSetParametersCallbackHandle::SharedPtr callback_handle;
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
