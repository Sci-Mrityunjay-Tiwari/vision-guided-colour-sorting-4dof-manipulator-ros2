# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.8)
project(manipulator_description)

# BUILD TOOL: ament_cmake package that only installs data files and one Python helper script.
find_package(ament_cmake REQUIRED)

# DATA: models, launch files, configs and worlds are copied to install/share/manipulator_description.
install(DIRECTORY launch meshes urdf rviz worlds config DESTINATION share/${PROJECT_NAME})

# SCRIPTS: executables reachable with "ros2 run manipulator_description <name>".
install(PROGRAMS scripts/release_objects.py DESTINATION lib/${PROJECT_NAME})

ament_package()
