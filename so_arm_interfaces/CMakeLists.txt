cmake_minimum_required(VERSION 3.10)
project(so_arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ResultCode.msg"
  "action/Pick.action"
  "action/Place.action"
  "action/MoveToPose.action"
  "action/Gripper.action"
  "srv/CheckPose.srv"
  "srv/AddObject.srv"
  "srv/RemoveObject.srv"
  DEPENDENCIES geometry_msgs shape_msgs
)

ament_package()
