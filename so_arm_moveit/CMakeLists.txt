cmake_minimum_required(VERSION 3.22)
project(so_arm_moveit LANGUAGES NONE)  # config plus Python nodes, no compiler needed

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

# Python nodes (so_arm_moveit/*.py), runnable as `ros2 run so_arm_moveit <name>`.
ament_python_install_package(${PROJECT_NAME})
set(PYTHON_ENTRY_POINTS
  leader_servo_node:leader_servo_node
)
if(WIN32)
  # Windows cannot execute extension-less shebang scripts (launch/`ros2 run` look for <name>.exe etc.).
  # Install <name>.exe (setuptools' console launcher) + <name>-script.py, as so_arm_control does.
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
  set(body "import sys\nfrom so_arm_moveit.${module} import main\nsys.exit(main())\n")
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
    install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
