cmake_minimum_required(VERSION 3.16)
project(lux_sim_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/generate_solar_farm_sdf.py
    scripts/pv_array_marker_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
