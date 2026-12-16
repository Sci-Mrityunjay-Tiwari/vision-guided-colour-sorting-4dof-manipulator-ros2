# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""gazebo.launch.py - start the work cell in Gazebo and connect it to ROS 2.

Starts: Gazebo (world + GUI), robot_state_publisher, robot spawner, ROS<->Gazebo bridge, camera TFs and
the start-up object release. Controllers are spawned by the launch file that includes this one.
Run alone:  ros2 launch manipulator_description gazebo.launch.py gui:=true
"""
import os
import shutil
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

IS_IGNITION = os.environ.get('ROS_DISTRO', 'humble') == 'humble'   # Humble pairs with Ignition Fortress


def control_plugin():
    """CONTROL PACKAGE DETECTION: 'gz' if gz_ros2_control's Gazebo library is installed, else 'ign'."""
    dirs = os.environ.get('LD_LIBRARY_PATH', '').split(':') + [f"/opt/ros/{os.environ.get('ROS_DISTRO', 'humble')}/lib"]
    return 'gz' if any(os.path.exists(os.path.join(d, 'libgz_ros2_control-system.so')) for d in dirs if d) else 'ign'


def gazebo_running(world):
    """DUPLICATE GUARD: True if a Gazebo process with this world is already alive (stale sims break TF/clock)."""
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            cmd = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='ignore')
        except OSError:
            continue
        if world in cmd and ('ign gazebo' in cmd or 'gz sim' in cmd or ('ign' in cmd and ' gazebo ' in cmd)) \
                and 'launch' not in cmd:
            return True
    return False


def start_gazebo(context):
    """GAZEBO PROCESS: 'ign gazebo' (Fortress) or 'gz sim' (newer). -r = start running, -s = headless server."""
    world = LaunchConfiguration('world').perform(context)
    if gazebo_running(world):
        raise RuntimeError('Gazebo is already running with this world. Close it first (pkill -f "ign gazebo").')
    if IS_IGNITION:
        cmd = [shutil.which('ruby') or 'ruby', shutil.which('ign') or 'ign', 'gazebo']
        tail = ['--force-version', '6']
    else:
        cmd, tail = ['gz', 'sim'], []
    cmd += ['-r', '-v', '3']
    if LaunchConfiguration('gui').perform(context).lower() in ('false', '0'):
        cmd.append('-s')
    return [ExecuteProcess(cmd=cmd + [world] + tail, output='screen', sigterm_timeout='5', sigkill_timeout='5')]


def generate_launch_description():
    share = get_package_share_directory('manipulator_description')
    cfg = lambda name: yaml.safe_load(open(os.path.join(share, 'config', name)))  # noqa: E731
    objects = [o['name'] for o in cfg('objects.yaml')['objects']]
    world_name = 'pick_place_world'

    # ARGUMENTS
    args = [
        DeclareLaunchArgument('model', default_value=os.path.join(share, 'urdf', 'manipulator.urdf.xacro')),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', f'{world_name}.sdf')),
        DeclareLaunchArgument('gui', default_value='true', description='false = headless Gazebo (faster)'),
    ]

    # RESOURCE PATHS: lets Gazebo resolve model:// and package:// URIs (both variable names for old/new Gazebo).
    res = str(Path(share).parent.resolve())
    env = [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', res), SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', res)]
    # SYSTEM PLUGIN PATHS: tell Gazebo where the gz_ros2_control library lives (/opt/ros/<distro>/lib),
    # otherwise it reports "Failed to load system plugin [gz_ros2_control-system]".
    plug = ':'.join(p for p in [f"/opt/ros/{os.environ.get('ROS_DISTRO', 'humble')}/lib",
                                os.environ.get('LD_LIBRARY_PATH', '')] if p)
    env += [SetEnvironmentVariable(v, plug + (':' + os.environ[v] if os.environ.get(v) else ''))
            for v in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', 'GZ_SIM_SYSTEM_PLUGIN_PATH')]

    # ROBOT DESCRIPTION: XACRO expanded at launch time with the simulator flavour of this ROS distro.
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model'), f' is_sim:=true is_ignition:={str(IS_IGNITION).lower()}',
                 f' control_plugin:={control_plugin()}']),
        value_type=str)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # SPAWN: inserts the robot from /robot_description. The URDF itself fixes it to the world at mount_xyz.
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'manipulator'])

    # BRIDGE: Gazebo <-> ROS topics.  '[' = Gazebo->ROS,  ']' = ROS->Gazebo.
    bridge_topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for cam in ('left_camera', 'right_camera'):
        bridge_topics += [f'/{cam}/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                          f'/{cam}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
    # Ground-truth poses of every model (used only to SCORE the experiment, never to guide the robot).
    bridge_topics.append(f'/world/{world_name}/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
    for obj in objects:   # grasp attach/detach commands
        bridge_topics += [f'/manipulator/{obj}/{a}@std_msgs/msg/Empty]gz.msgs.Empty' for a in ('attach', 'detach')]
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge_topics, output='screen',
                  remappings=[(f'/world/{world_name}/pose/info', '/gz_poses')])

    # CAMERA TFs: world -> left/right camera frames, needed to turn pixels into table coordinates.
    cams = cfg('cameras.yaml')['cameras']
    cam_tfs = [Node(package='tf2_ros', executable='static_transform_publisher', name=f"{c['name']}_static_tf",
                    parameters=[{'use_sim_time': True}],
                    arguments=['--x', str(c['xyz'][0]), '--y', str(c['xyz'][1]), '--z', str(c['xyz'][2]),
                               '--roll', str(c['rpy'][0]), '--pitch', str(c['rpy'][1]), '--yaw', str(c['rpy'][2]),
                               '--frame-id', 'world', '--child-frame-id', c['frame']]) for c in cams]

    # START-UP RELEASE: Gazebo attaches every DetachableJoint when the robot spawns; free the objects at once.
    release = Node(package='manipulator_description', executable='release_objects.py', output='screen',
                   parameters=[{'objects': objects, 'use_sim_time': True}])
    release_after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[release]))

    return LaunchDescription(args + env + [rsp, OpaqueFunction(function=start_gazebo), spawn, bridge,
                                           release_after_spawn] + cam_tfs)
