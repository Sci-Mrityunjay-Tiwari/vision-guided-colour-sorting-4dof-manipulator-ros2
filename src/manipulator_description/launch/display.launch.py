# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""display.launch.py - inspect the robot model in RViz with joint sliders (no simulator, no controllers).

Run:  ros2 launch manipulator_description display.launch.py
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def camera_tf_nodes(share, use_sim_time=False):
    """STATIC CAMERA TFs: publish world->camera frames from config/cameras.yaml (shared with gazebo.launch.py)."""
    with open(os.path.join(share, 'config', 'cameras.yaml')) as f:
        cams = yaml.safe_load(f)['cameras']
    return [Node(package='tf2_ros', executable='static_transform_publisher', name=f"{c['name']}_static_tf",
                 parameters=[{'use_sim_time': use_sim_time}],
                 arguments=['--x', str(c['xyz'][0]), '--y', str(c['xyz'][1]), '--z', str(c['xyz'][2]),
                            '--roll', str(c['rpy'][0]), '--pitch', str(c['rpy'][1]), '--yaw', str(c['rpy'][2]),
                            '--frame-id', 'world', '--child-frame-id', c['frame']])
            for c in cams]


def generate_launch_description():
    share = get_package_share_directory('manipulator_description')

    # MODEL ARGUMENT: path of the XACRO file; is_sim:=false selects mock hardware (no Gazebo plugins needed).
    model_arg = DeclareLaunchArgument('model', default_value=os.path.join(share, 'urdf', 'manipulator.urdf.xacro'))
    robot_description = ParameterValue(Command(['xacro ', LaunchConfiguration('model'), ' is_sim:=false']),
                                       value_type=str)

    return LaunchDescription([
        model_arg,
        # ROBOT STATE PUBLISHER: URDF + joint angles -> TF tree of every link.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # JOINT SLIDERS: GUI that publishes /joint_states so the model can be posed by hand.
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        *camera_tf_nodes(share),
        # RVIZ: 3-D viewer with the project layout.
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')]),
    ])
