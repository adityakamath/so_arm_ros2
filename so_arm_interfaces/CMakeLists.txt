cmake_minimum_required(VERSION 3.10)
project(so_arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StartSession.srv"
  "srv/StartEpisode.srv"
  "srv/EndEpisode.srv"
  "srv/ReplayEpisode.srv"
)

ament_package()
