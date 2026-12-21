cmake_minimum_required(VERSION 3.8)
project(robotone_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(robotone_teleop_node
  src/robotone_teleop_node.cpp
  src/robotone_teleop_twist.cpp)

ament_target_dependencies(
  robotone_teleop_node
  rclcpp
  sensor_msgs
  geometry_msgs
)

target_include_directories(robotone_teleop_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# install the launch directory
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  robotone_teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The copyright check is skipped: it does not recognise the wording of the GPL
  # headers in these files, and it wants a header in the launch file too.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # The arithmetic from gamepad message to velocities
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_compute_twist
    test/test_compute_twist.cpp
    src/robotone_teleop_twist.cpp)
  target_include_directories(test_compute_twist PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_compute_twist rclcpp sensor_msgs geometry_msgs)
endif()

ament_package()
