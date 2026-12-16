# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""controller.launch.py - start ros2_control controllers.

is_sim:=True  (default) controllers run inside Gazebo; only the spawners are started here.
is_sim:=False starts robot_state_publisher + ros2_control_node with mock hardware (no simulator) - useful to
              test MoveIt/controllers on any PC, and the template for the real prototype's hardware driver.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    is_sim = LaunchConfiguration('is_sim')
    urdf = os.path.join(get_package_share_directory('manipulator_description'), 'urdf', 'manipulator.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf, ' is_sim:=', is_sim]), value_type=str)
    controllers_yaml = os.path.join(get_package_share_directory('manipulator_controller'), 'config',
                                    'manipulator_controllers.yaml')

    # SPAWNERS: load + activate each controller in the controller_manager (Gazebo's or the mock one).
    spawners = [Node(package='controller_manager', executable='spawner', output='screen',
                     arguments=[name, '--controller-manager', '/controller_manager',
                                '--controller-manager-timeout', '120'])
                for name in ('joint_state_broadcaster', 'arm_controller', 'gripper_controller')]

    return LaunchDescription([
        DeclareLaunchArgument('is_sim', default_value='True'),
        # MOCK-HARDWARE MODE ONLY: TF publisher and the standalone controller manager.
        Node(package='robot_state_publisher', executable='robot_state_publisher', condition=UnlessCondition(is_sim),
             parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node', condition=UnlessCondition(is_sim),
             parameters=[{'robot_description': robot_description}, controllers_yaml], output='screen'),
        *spawners,
    ])
