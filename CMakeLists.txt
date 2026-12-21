cmake_minimum_required(VERSION 3.8)
project(uts_lambo_sim_v6)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds urdf docs
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/arena_markers.py scripts/waypoint_navigator.py scripts/nav_core.py scripts/photo_utils.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
