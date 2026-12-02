cmake_minimum_required(VERSION 3.8)
project(wheelchair_sim_fixed)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  wheelchair_sim/obstacle_detection.py
  wheelchair_sim/safety_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

