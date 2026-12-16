# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.8)
project(manipulator_controller)

# BUILD TOOLS: ament_cmake for data/launch install, ament_cmake_python for the Python module.
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# PYTHON MODULE: makes "import manipulator_controller" available.
ament_python_install_package(${PROJECT_NAME})

# DATA: launch files and controller configuration -> install/share/manipulator_controller.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# EXECUTABLES: "ros2 run manipulator_controller <file>.py" (names kept with .py as used in launch files).
install(PROGRAMS
  ${PROJECT_NAME}/object_detector.py
  ${PROJECT_NAME}/pick_place_experiment.py
  ${PROJECT_NAME}/analyze_results.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ${PROJECT_NAME}/slider_control.py DESTINATION lib/${PROJECT_NAME} RENAME slider_control)

ament_package()
