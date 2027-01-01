cmake_minimum_required(VERSION 3.16)
project(lux_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SystemStatus.msg"
  "msg/SafetyStatus.msg"
  "msg/GnssHeading.msg"
  "msg/PanelEdgeObservation.msg"
  "srv/SetRtkFaultMode.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
