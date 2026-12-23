cmake_minimum_required(VERSION 3.8)
project(estun_moveit_control)

 #默认使用C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

# 添加可执行文件
add_executable(estun_control_joint
  src/estun_control_joint.cpp
)
add_executable(estun_control
  src/estun_control.cpp
)
# 添加依赖项
ament_target_dependencies(estun_control
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  sensor_msgs
  trajectory_msgs
  tf2_ros
  tf2_geometry_msgs
  rclcpp_action
)
ament_target_dependencies(estun_control_joint
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  sensor_msgs
  trajectory_msgs
  tf2_ros
  tf2_geometry_msgs
  rclcpp_action
)

# 包含目录
target_include_directories(estun_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 安装目标
install(TARGETS 
  estun_control
  estun_control_joint
  DESTINATION lib/${PROJECT_NAME}
)



ament_package()
