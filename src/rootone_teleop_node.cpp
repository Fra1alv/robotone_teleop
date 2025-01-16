#include "robotone_teleop/robtone_teleop_twist.hpp"

int main(int argc, char * argv[])
{
  // Initialization
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  // Create Teleop node
  auto teleop_twist_node =
    std::make_shared<robotone::teleop::RobotoneTeleopTwist>("robotone_teleop_twist_node");

  // Run node
  executor->add_node(teleop_twist_node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}
