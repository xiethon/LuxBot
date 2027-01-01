cmake_minimum_required(VERSION 3.16)
project(lux_sim_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/generate_sim_world_sdf.py
    scripts/sim_world_visualizer_node.py
    scripts/sim_safety_mcu_node.py
    scripts/sim_rtk_injector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
