cmake_minimum_required(VERSION 3.16)
project(lux_hardware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(lux_interfaces REQUIRED)

add_executable(hardware_bridge_node src/hardware_bridge_node.cpp)
ament_target_dependencies(hardware_bridge_node rclcpp lux_interfaces)

install(TARGETS hardware_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
