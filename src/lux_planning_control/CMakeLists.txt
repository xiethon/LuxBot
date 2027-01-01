cmake_minimum_required(VERSION 3.16)
project(lux_planning_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(lux_interfaces REQUIRED)

add_executable(planning_control_node src/planning_control_node.cpp)
ament_target_dependencies(
  planning_control_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_srvs
  tf2
  lux_interfaces
)

install(TARGETS planning_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
