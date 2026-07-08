cmake_minimum_required(VERSION 3.10.2)
project(er210_7axis_gazebo)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config xacro scripts DESTINATION share/${PROJECT_NAME})

ament_package()
