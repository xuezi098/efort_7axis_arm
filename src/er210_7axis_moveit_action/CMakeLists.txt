cmake_minimum_required(VERSION 3.10.2)
project(er210_7axis_moveit_action)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/moveit_action_server.py
  scripts/collision_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
