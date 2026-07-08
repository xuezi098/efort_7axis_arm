cmake_minimum_required(VERSION 3.10.2)
project(er210_7axis_kinematics_service)

find_package(ament_cmake REQUIRED)

# Install Python scripts
install(PROGRAMS
  scripts/kinematics_server.py
  scripts/debug_chain.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
