# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""pick_place_experiment.launch.py - full experiment in one command.

Order:  Gazebo + robot + bridge -> joint_state_broadcaster -> arm_controller -> gripper_controller ->
        MoveIt, object detector, RViz, rqt_image_view, experiment node.
Examples:
  ros2 launch manipulator_controller pick_place_experiment.launch.py
  ros2 launch manipulator_controller pick_place_experiment.launch.py trials:=10 randomize_xy:=0.06 randomize_yaw:=0.5
  ros2 launch manipulator_controller pick_place_experiment.launch.py run_experiment:=false     (scene only)
  ros2 launch manipulator_controller pick_place_experiment.launch.py use_ground_truth:=true    (perception ablation)
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory('manipulator_description')
    ctrl = get_package_share_directory('manipulator_controller')
    LC = LaunchConfiguration

    # LAUNCH ARGUMENTS (name, default, help)
    arg_specs = [('trials', '1', 'number of trials; objects are reset between trials'),
                 ('run_experiment', 'true', 'false = bring up the scene only'),
                 ('gui', 'true', 'Gazebo GUI (false = headless, faster)'),
                 ('rviz', 'true', 'open RViz'), ('image_view', 'true', 'open rqt_image_view'),
                 ('use_ground_truth', 'false', 'targets from Gazebo poses instead of cameras (ablation)'),
                 ('reset_objects', 'true', 'teleport objects to start poses before every trial'),
                 ('randomize_xy', '0.0', 'uniform random offset of object x/y per trial (m)'),
                 ('randomize_yaw', '0.0', 'uniform random yaw offset per trial (rad)'),
                 ('seed', '0', 'random seed (reproducible layouts)'),
                 ('planner_id', 'RRTConnectkConfigDefault', 'OMPL planner configuration'),
                 ('output_dir', '~/pick_place_results', 'folder for pick_place_metrics.csv'),
                 ('shutdown_on_finish', 'false', 'close everything when the experiment ends (batch runs)')]
    args = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in arg_specs]

    # MOVEIT PARAMETERS shared with RViz (loaded from moveit.launch.py to keep one definition).
    spec = importlib.util.spec_from_file_location('moveit_launch', os.path.join(ctrl, 'launch', 'moveit.launch.py'))
    moveit_launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(moveit_launch)
    mp = moveit_launch.moveit_params()

    # SIMULATION: Gazebo world, robot, bridge, camera TFs.
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'gazebo.launch.py')),
                                      launch_arguments={'gui': LC('gui')}.items())

    # CONTROLLER SPAWNERS: started one after another (parallel spawning can race inside Gazebo's manager).
    def spawner(name):
        return Node(package='controller_manager', executable='spawner', name=f'spawn_{name}', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '120'])
    jsb, arm, grip = spawner('joint_state_broadcaster'), spawner('arm_controller'), spawner('gripper_controller')

    # MOTION PLANNING
    move_group = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(ctrl, 'launch',
                                                                                     'moveit.launch.py')))

    # PERCEPTION: two-camera detector (fused world-frame object positions + annotated image).
    detector = Node(package='manipulator_controller', executable='object_detector.py', output='screen',
                    parameters=[{'use_sim_time': True}])

    # VISUALISATION
    rviz = Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(LC('rviz')),
                arguments=['-d', os.path.join(desc, 'rviz', 'experiment.rviz')],
                parameters=[{k: mp[k] for k in ('robot_description', 'robot_description_semantic',
                                                'robot_description_kinematics')}, {'use_sim_time': True}])
    image_view = Node(package='rqt_image_view', executable='rqt_image_view', arguments=['/object_detection/image'],
                      condition=IfCondition(LC('image_view')), output='log')

    # EXPERIMENT NODE: typed parameters so "0" and "0.0" are both accepted from the command line.
    typed = lambda name, t: ParameterValue(LC(name), value_type=t)  # noqa: E731
    experiment = Node(
        package='manipulator_controller', executable='pick_place_experiment.py', output='screen',
        condition=IfCondition(LC('run_experiment')),
        parameters=[{'use_sim_time': True, 'trials': typed('trials', int),
                     'use_ground_truth': typed('use_ground_truth', bool),
                     'reset_objects': typed('reset_objects', bool), 'randomize_xy': typed('randomize_xy', float),
                     'randomize_yaw': typed('randomize_yaw', float), 'seed': typed('seed', int),
                     'planner_id': LC('planner_id'), 'output_dir': LC('output_dir')}])

    # SEQUENCING: each spawner starts when the previous one has finished; the rest follows the last one.
    # The experiment starts 10 s later so the detector has a full detection history.
    sequence = [
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[grip])),
        RegisterEventHandler(OnProcessExit(target_action=grip, on_exit=[
            move_group, detector, rviz, image_view, TimerAction(period=10.0, actions=[experiment])])),
        # BATCH MODE: when the experiment node exits, shut the whole launch down so the next batch can start.
        RegisterEventHandler(OnProcessExit(target_action=experiment, on_exit=[EmitEvent(event=Shutdown(
            reason='experiment finished'))]), condition=IfCondition(LC('shutdown_on_finish'))),
    ]
    return LaunchDescription(args + [gazebo, jsb] + sequence)
