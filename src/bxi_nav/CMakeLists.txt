cmake_minimum_required(VERSION 3.8)
project(nav)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(bxi_nav_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav_2d_utils REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_collision_monitor REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav2_rotation_shim_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(indoor_nav_goal src/main.cpp)
add_executable(nav_odom src/nav_odom.cpp)
add_executable(collision_monitor_with_status src/collision_monitor_with_status.cpp)
ament_target_dependencies(collision_monitor_with_status
  nav2_collision_monitor bxi_nav_interfaces std_msgs)
add_library(obstacle_progress_checker SHARED src/obstacle_progress_checker.cpp)
ament_target_dependencies(obstacle_progress_checker nav2_controller pluginlib std_msgs)
pluginlib_export_plugin_description_file(nav2_core obstacle_progress_checker_plugin.xml)
add_library(goal_rotation_shim_controller SHARED
  src/goal_rotation_shim_controller.cpp
)

ament_target_dependencies(goal_rotation_shim_controller
  nav_2d_utils
  nav2_core
  nav2_rotation_shim_controller
  pluginlib
  std_msgs
)

pluginlib_export_plugin_description_file(
  nav2_core goal_rotation_shim_controller_plugin.xml)

add_library(mppi_local_plan_controller SHARED src/mppi_local_plan_controller.cpp)
ament_target_dependencies(mppi_local_plan_controller
  nav2_core nav2_mppi_controller nav_msgs pluginlib tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core mppi_local_plan_controller_plugin.xml)

ament_target_dependencies(indoor_nav_goal
  bxi_nav_interfaces
  geometry_msgs
  nav_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_srvs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_target_dependencies(nav_odom
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  indoor_nav_goal
  nav_odom
  collision_monitor_with_status
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS goal_rotation_shim_controller obstacle_progress_checker mppi_local_plan_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.swp" EXCLUDE
  PATTERN ".staging" EXCLUDE
)


ament_package()
