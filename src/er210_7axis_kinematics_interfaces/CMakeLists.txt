cmake_minimum_required(VERSION 3.10.2)
project(er210_7axis_kinematics_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Position.msg"
  "srv/GetFK.srv"
  "srv/GetIK.srv"
  "srv/CurrentPosition.srv"
  "action/MoveGoal.action"
  DEPENDENCIES geometry_msgs
)

ament_package()
