cmake_minimum_required(VERSION 3.8)
project(s360eco_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED) 
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(control_msgs REQUIRED)

add_executable(subscribe_joint_states_from_controller src/subscribe_joint_states_from_controller.cpp)
ament_target_dependencies(
  subscribe_joint_states_from_controller
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
)

add_executable(publish_sequence_to_controller src/publish_sequence_to_controller.cpp)
ament_target_dependencies(
  publish_sequence_to_controller
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "moveit_msgs"
  "control_msgs"
  "rclcpp_action"
  "trajectory_msgs"
)

install(TARGETS 
  subscribe_joint_states_from_controller
  publish_sequence_to_controller
  DESTINATION lib/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
