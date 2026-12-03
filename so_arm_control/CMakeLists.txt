cmake_minimum_required(VERSION 3.16)
project(so_arm_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pinocchio REQUIRED)

# Python nodes, launch files and config (what setup.py used to install).
ament_python_install_package(${PROJECT_NAME})

# The nodes were console_scripts entry points; keep `ros2 run so_arm_control <name>` working.
set(PYTHON_ENTRY_POINTS
  joint_trajectory_bridge:joint_trajectory_bridge_node
  bool_toggle_node:bool_toggle_node
  teleop_ik_node:teleop_ik_node
  target_visualizer_node:target_visualizer_node
  joint_state_switch_node:joint_state_switch_node
  teleop_support_node:teleop_support_node
)
foreach(entry ${PYTHON_ENTRY_POINTS})
  string(REPLACE ":" ";" parts ${entry})
  list(GET parts 0 executable)
  list(GET parts 1 module)
  set(script ${CMAKE_CURRENT_BINARY_DIR}/scripts/${executable})
  file(WRITE ${script}
    "#!/usr/bin/env python3\nimport sys\nfrom so_arm_control.${module} import main\nsys.exit(main())\n")
  install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
endforeach()

# Chainable controller: adds the gravity sag to the position commands in front of the hardware.
add_library(sag_compensator SHARED src/sag_compensator.cpp)
target_compile_features(sag_compensator PUBLIC cxx_std_17)
target_include_directories(sag_compensator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(sag_compensator PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp_lifecycle::rclcpp_lifecycle
  pinocchio::pinocchio)
pluginlib_export_plugin_description_file(controller_interface sag_compensator_plugin.xml)

install(TARGETS sag_compensator
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sag_compensator test/test_sag_compensator.cpp)
  target_link_libraries(test_sag_compensator sag_compensator)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface hardware_interface pluginlib rclcpp_lifecycle pinocchio)
ament_package()
