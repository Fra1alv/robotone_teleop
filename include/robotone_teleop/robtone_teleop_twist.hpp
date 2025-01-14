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
};

}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_TELEOP__ROBOTONE_TELEOP_TWIST__HPP_
