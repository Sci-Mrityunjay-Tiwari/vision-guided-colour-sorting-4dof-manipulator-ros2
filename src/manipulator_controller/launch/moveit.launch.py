# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""moveit.launch.py - MoveIt 2 move_group (motion planning + trajectory execution).

Run alone (after Gazebo + controllers):  ros2 launch manipulator_controller moveit.launch.py
moveit_params() is also imported by pick_place_experiment.launch.py so RViz gets the same robot model.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def control_plugin():
    """CONTROL PACKAGE DETECTION: 'gz' if gz_ros2_control's Gazebo library is installed, else 'ign'."""
    dirs = os.environ.get('LD_LIBRARY_PATH', '').split(':') + [f"/opt/ros/{os.environ.get('ROS_DISTRO', 'humble')}/lib"]
    return 'gz' if any(os.path.exists(os.path.join(d, 'libgz_ros2_control-system.so')) for d in dirs if d) else 'ign'


def moveit_params(is_sim=True):
    """MOVEIT CONFIGURATION: URDF, SRDF, IK, joint limits, OMPL pipeline and controller mapping as ROS params."""
    share = get_package_share_directory('manipulator_description')
    load = lambda f: yaml.safe_load(open(os.path.join(share, 'config', f)))  # noqa: E731
    urdf = xacro.process_file(os.path.join(share, 'urdf', 'manipulator.urdf.xacro'), mappings={
        'is_sim': str(is_sim).lower(),
        'is_ignition': str(os.environ.get('ROS_DISTRO', 'humble') == 'humble').lower(),
        'control_plugin': control_plugin()}).toxml()
    return {
        'robot_description': urdf,                                                  # kinematic model
        'robot_description_semantic': open(os.path.join(share, 'config', 'manipulator.srdf')).read(),  # groups
        'robot_description_kinematics': load('kinematics.yaml'),                    # IK solver
        'robot_description_planning': load('joint_limits.yaml'),                    # velocity/accel limits
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': load('ompl_planning.yaml'),
        **load('moveit_controllers.yaml'),                                          # execution via ros2_control
        'moveit_manage_controllers': True,
        # PLANNING SCENE MONITOR: publish the scene so RViz shows obstacles and attached objects.
        'publish_planning_scene': True, 'publish_geometry_updates': True,
        'publish_state_updates': True, 'publish_transforms_updates': True,
        'publish_robot_description_semantic': True,
    }


def generate_launch_description():
    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[moveit_params(), {'use_sim_time': True}]),
    ])
