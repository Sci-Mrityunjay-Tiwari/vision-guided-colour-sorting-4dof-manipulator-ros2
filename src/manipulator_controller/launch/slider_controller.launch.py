# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""slider_controller.launch.py - jog the robot with GUI sliders.

With Gazebo:   terminal 1: ros2 launch manipulator_description gazebo.launch.py
               terminal 2: ros2 launch manipulator_controller slider_controller.launch.py
Without sim:   ros2 launch manipulator_controller slider_controller.launch.py is_sim:=False
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('manipulator_controller'),
                                                   'launch', 'controller.launch.py')),
        launch_arguments={'is_sim': LaunchConfiguration('is_sim')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('is_sim', default_value='True'),
        controller,
        # SLIDER GUI: publishes desired angles on /joint_commands (remapped so it does not fake /joint_states).
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             remappings=[('/joint_states', '/joint_commands')]),
        # FORWARDER: sliders -> controller trajectories.
        Node(package='manipulator_controller', executable='slider_control'),
    ])
