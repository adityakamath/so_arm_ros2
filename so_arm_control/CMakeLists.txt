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
  droop_calibration_node:droop_calibration_node
)
if(WIN32)
  # Windows cannot execute extension-less shebang scripts (launch/`ros2 run` look for <name>.exe etc.).
  # Install what ament_python used to: <name>.exe (setuptools' console launcher) + <name>-script.py.
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import os, setuptools; print(os.path.join(os.path.dirname(setuptools.__file__), 'cli-64.exe'))"
    OUTPUT_VARIABLE WIN_SCRIPT_LAUNCHER OUTPUT_STRIP_TRAILING_WHITESPACE)
  file(TO_CMAKE_PATH "${WIN_SCRIPT_LAUNCHER}" WIN_SCRIPT_LAUNCHER)  # backslashes are escapes in cmake_install.cmake
  if(NOT EXISTS "${WIN_SCRIPT_LAUNCHER}")
    message(FATAL_ERROR "setuptools' console launcher not found (${WIN_SCRIPT_LAUNCHER}); `pip install setuptools`")
  endif()
endif()
foreach(entry ${PYTHON_ENTRY_POINTS})
  string(REPLACE ":" ";" parts ${entry})
  list(GET parts 0 executable)
  list(GET parts 1 module)
  set(body "import sys\nfrom so_arm_control.${module} import main\nsys.exit(main())\n")
  if(WIN32)
    # The launcher runs the interpreter named on the script's #! line and fails ("failed to create
    # process") without one, so name the build's own Python (the active pixi environment).
    file(TO_NATIVE_PATH "${Python3_EXECUTABLE}" WIN_PYTHON)
    set(script ${CMAKE_CURRENT_BINARY_DIR}/scripts/${executable}-script.py)
    file(WRITE ${script} "#!${WIN_PYTHON}\n${body}")
    install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
    install(FILES ${WIN_SCRIPT_LAUNCHER} DESTINATION lib/${PROJECT_NAME} RENAME ${executable}.exe)
  else()
    set(script ${CMAKE_CURRENT_BINARY_DIR}/scripts/${executable})
    file(WRITE ${script} "#!/usr/bin/env python3\n${body}")
    # --symlink-install links the installed script to this file, so it must be executable itself
    # (a copying install sets the mode on the copy).
    file(CHMOD ${script} PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE
         WORLD_READ WORLD_EXECUTE)
    install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
  endif()
endforeach()

# Chainable controller: adds the gravity droop to the position commands in front of the hardware.
add_library(droop_compensator SHARED src/droop_compensator.cpp)
target_compile_features(droop_compensator PUBLIC cxx_std_17)
if(WIN32)
  # Windows DLLs export nothing by default; without this the test (and any other consumer)
  # cannot link against DroopCompensator. No-op on Linux/macOS, which export by default.
  set_target_properties(droop_compensator PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
target_include_directories(droop_compensator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(droop_compensator PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp_lifecycle::rclcpp_lifecycle
  pinocchio::pinocchio)
pluginlib_export_plugin_description_file(controller_interface droop_compensator_plugin.xml)

install(TARGETS droop_compensator
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_droop_compensator test/test_droop_compensator.cpp)
  target_link_libraries(test_droop_compensator droop_compensator)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface hardware_interface pluginlib rclcpp_lifecycle pinocchio)
ament_package()
