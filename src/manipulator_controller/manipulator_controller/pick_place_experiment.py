#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""pick_place_experiment.py - vision-guided colour-sorting pick-and-place with MoveIt, plus metrics logging.

For every trial:  reset objects (optional, with random offsets) -> arm home -> collect fused camera detections ->
match detections to the object catalogue -> for each object: approach, grasp, lift, carry to the bin of its
colour, release -> verify grasp and placement against Gazebo ground truth -> write one CSV row per object.
Ground truth (/gz_poses) is used only to score results unless use_ground_truth:=true (perception ablation).
"""
import csv
import math
import random
import shutil
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MotionPlanRequest, MoveItErrorCodes, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint

ERROR_NAMES = {getattr(MoveItErrorCodes, k): k for k in dir(type(MoveItErrorCodes)) if k.isupper()}
TOUCH_LINKS = ['horizontal_arm', 'claw_support', 'gripper_left', 'gripper_right', 'tool_link']
# BIN SLOTS: where the 1st, 2nd and 3rd object of a colour land, relative to the bin centre (m). Spreading the
# drops stops objects piling up in the middle (the 10-trial data showed 3rd objects failing on top of a pile).
BIN_SLOTS = [(-0.10, -0.06), (0.10, -0.06), (0.0, 0.08)]


def tf_matrix(t):
    """TRANSFORM -> 4x4 MATRIX (rotation from the quaternion, then the translation)."""
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return m


class StepFailed(Exception):
    """Raised when one stage of a pick-and-place cycle fails (the stage name is the message)."""


class PickPlaceExperiment(Node):

    def __init__(self):
        super().__init__('pick_place_experiment')
        # PARAMETERS: geometry values (m, rad) were verified offline for reachability and table clearance.
        defaults = {
            'objects_file': '', 'trials': 1, 'world_name': 'pick_place_world',
            'planner_id': 'RRTConnectkConfigDefault', 'planning_time': 5.0, 'planning_attempts': 5,
            'velocity_scaling': 0.5, 'acceleration_scaling': 0.5,
            'grasp_clearance': 0.12,     # TCP height above the object top at grasp (claw cannot go lower: table)
            'grasp_fallbacks': [0.16, 0.20],   # higher grasp clearances tried if the first one has no valid plan
            'approach_height': 0.20,     # vertical stand-off for pre-grasp / lift
            'place_height': 1.12,        # TCP height above the bin when releasing (hanging object clears the walls)
            'gripper_open': -0.55, 'gripper_grip': -0.4,   # claw angles: wider would hit neighbouring objects
            'detection_window': 3.0, 'association_threshold': 0.35,
            'reset_objects': True, 'randomize_xy': 0.0, 'randomize_yaw': 0.0, 'seed': 0,
            'use_ground_truth': False, 'settle_time': 1.5, 'action_timeout': 600.0,
            'output_dir': '~/pick_place_results',
        }
        for k, v in defaults.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        random.seed(self.seed)

        # OBJECT CATALOGUE: names, colours, sizes, nominal poses, bins and obstacles (config/objects.yaml).
        path = self.objects_file or str(Path(get_package_share_directory('manipulator_description'))
                                        / 'config' / 'objects.yaml')
        cfg = yaml.safe_load(open(path))
        self.objects, self.bins, self.obstacles = cfg['objects'], cfg['bins'], cfg.get('obstacles', [])
        self.table_height = cfg['table_height']

        # ROS INTERFACES: MoveIt action, gripper trajectory action, planning-scene service, attach/detach topics.
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.exec_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.attached = set()                                # objects attached in the MoveIt scene
        self.gripper_client = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.attach_pub = {o['name']: self.create_publisher(Empty, f"/manipulator/{o['name']}/attach", 10)
                           for o in self.objects}
        self.detach_pub = {o['name']: self.create_publisher(Empty, f"/manipulator/{o['name']}/detach", 10)
                           for o in self.objects}

        # SENSOR INPUTS: fused detections per colour (buffered over a time window) and Gazebo ground truth.
        self.lock = threading.Lock()
        self.det_buffer = {c: [] for c in ('blue', 'green')}
        self.collecting = False
        for colour in self.det_buffer:
            self.create_subscription(PoseArray, f'/detected_objects/{colour}',
                                     lambda m, c=colour: self.detection_cb(c, m), 10)
        self.truth = {}
        self.create_subscription(TFMessage, '/gz_poses', self.truth_cb, 10)

        # OUTPUT FILE: one CSV row per object attempt, appended across runs (run_id separates runs).
        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = Path(self.output_dir).expanduser() / 'pick_place_metrics.csv'
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.rows = []

    # ================================================================== CALLBACKS
    def detection_cb(self, colour, msg):
        if self.collecting:
            with self.lock:
                self.det_buffer[colour].append([(p.position.x, p.position.y) for p in msg.poses])

    def truth_cb(self, msg):
        names = self.attach_pub.keys()
        with self.lock:
            for t in msg.transforms:
                if t.child_frame_id in names:
                    self.truth[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y,
                                                    t.transform.translation.z)

    # ================================================================== WAIT HELPERS
    def wait(self, future, label, timeout=None):
        """FUTURE WAIT: block this thread until a service/action future completes (executor spins elsewhere)."""
        end = time.monotonic() + (timeout or self.action_timeout)
        while rclpy.ok() and not future.done():
            if time.monotonic() > end:
                raise StepFailed(f'{label}_timeout')
            time.sleep(0.01)
        return future.result()

    def sim_sleep(self, seconds):
        """SIM-TIME SLEEP: waits in simulated seconds, so behaviour is identical on fast and slow PCs."""
        start = self.get_clock().now()
        wall_end = time.monotonic() + 20 * seconds + 5
        while rclpy.ok() and (self.get_clock().now() - start).nanoseconds < seconds * 1e9 \
                and time.monotonic() < wall_end:
            time.sleep(0.02)

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ================================================================== MOTION
    def plan_request(self):
        r = MotionPlanRequest(group_name='arm', planner_id=self.planner_id, pipeline_id='ompl',
                              num_planning_attempts=self.planning_attempts, allowed_planning_time=self.planning_time,
                              max_velocity_scaling_factor=self.velocity_scaling,
                              max_acceleration_scaling_factor=self.acceleration_scaling)
        r.start_state.is_diff = True
        return r

    def move(self, goal_constraints, label, stats, attempts=2):
        """MOVEIT PLAN, THEN EXECUTE: planning (MoveGroup, plan_only) and execution (ExecuteTrajectory) are separate
        calls, so planning time is measured exactly and a failure is reported as <label> (no plan) or
        <label>_exec (plan found, execution failed). Accumulates planning time, motion time and path length."""
        req = self.plan_request()
        req.goal_constraints.append(goal_constraints)
        goal = MoveGroup.Goal(request=req)
        goal.planning_options.plan_only = True
        for attempt in range(attempts):
            t0 = time.monotonic()
            handle = self.wait(self.move_client.send_goal_async(goal), label, 30.0)
            if not handle.accepted:
                raise StepFailed(f'{label}_rejected')
            result = self.wait(handle.get_result_async(), label).result
            stats['planning_time_s'] += time.monotonic() - t0          # wall-clock planning time
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                break
            self.get_logger().warn(f'{label}: planning attempt {attempt + 1} -> '
                                   f'{ERROR_NAMES.get(result.error_code.val, result.error_code.val)}')
        else:
            raise StepFailed(label)
        pts = result.planned_trajectory.joint_trajectory.points
        if pts:
            stats['motion_time_s'] += pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9
            stats['path_length_rad'] += sum(math.dist(a.positions, b.positions) for a, b in zip(pts, pts[1:]))
        handle = self.wait(self.exec_client.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=result.planned_trajectory)), label, 30.0)
        if not handle.accepted:
            raise StepFailed(f'{label}_exec')
        code = self.wait(handle.get_result_async(), label).result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().warn(f'{label}: execution {ERROR_NAMES.get(code, code)}')
            raise StepFailed(f'{label}_exec')

    def move_tcp(self, x, y, z, label, stats, tol=0.015):
        """POSITION GOAL: tool_link (TCP) inside a sphere of radius tol at (x, y, z). 3-DOF -> position only."""
        pc = PositionConstraint(link_name='tool_link', weight=1.0)
        pc.header.frame_id = 'world'
        pc.constraint_region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tol]))
        pc.constraint_region.primitive_poses.append(self.pose(x, y, z))
        self.move(Constraints(position_constraints=[pc]), label, stats)

    def move_home(self, stats=None):
        """JOINT GOAL: all arm joints at 0 (upright pose that keeps the cameras' view of the table clear)."""
        c = Constraints(joint_constraints=[JointConstraint(joint_name=f'joint_{i}', position=0.0, tolerance_above=0.02,
                                                           tolerance_below=0.02, weight=1.0) for i in (1, 2, 3)])
        self.move(c, 'home', stats or self.new_stats())

    def gripper(self, position, label):
        """CLAW COMMAND: 1 s trajectory for joint_4 (joint_5 mirrors it)."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint_4']
        goal.trajectory.points = [JointTrajectoryPoint(positions=[position])]
        goal.trajectory.points[0].time_from_start.sec = 1
        handle = self.wait(self.gripper_client.send_goal_async(goal), label, 30.0)
        if not handle.accepted or self.wait(handle.get_result_async(), label).result.error_code != 0:
            raise StepFailed(label)

    # ================================================================== PLANNING SCENE
    @staticmethod
    def pose(x, y, z):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.w = 1.0
        return p

    def collision_object(self, oid, shape, dims, xyz, op=CollisionObject.ADD):
        co = CollisionObject(id=oid, operation=op)
        co.header.frame_id = 'world'
        if op == CollisionObject.ADD:
            co.primitives.append(SolidPrimitive(type=shape, dimensions=[float(d) for d in dims]))
            co.primitive_poses.append(self.pose(*xyz))
        return co

    def object_geometry(self, obj, x, y):
        """BOUNDING CYLINDER: yaw is not estimated by the cameras, so each object is a yaw-free cylinder.
        It floats 3 cm above the table so the attached object never starts a plan in contact with the table."""
        s = obj['size']
        radius, height = (s[0], s[1]) if obj['shape'] == 'cylinder' else (math.hypot(s[0], s[1]) / 2, s[2])
        return SolidPrimitive.CYLINDER, [height, radius], (x, y, self.table_height + height / 2 + 0.03)

    def apply_scene(self, world=(), attached=()):
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = list(world)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = list(attached)
        if not self.wait(self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)), 'scene', 30.0).success:
            self.get_logger().warn('Planning scene update was not applied.')

    def build_scene(self, targets):
        """SCENE SETUP: table, both bins (solid boxes) and every detected object become MoveIt obstacles."""
        world = [self.collision_object(o['name'], SolidPrimitive.BOX, o['size'], o['centre']) for o in self.obstacles]
        for colour, b in self.bins.items():
            world.append(self.collision_object(b['name'], SolidPrimitive.BOX, b['size'],
                                               (*b['centre'], b['base_z'] + b['size'][2] / 2)))
        for obj, (x, y) in targets:
            shape, dims, xyz = self.object_geometry(obj, x, y)
            world.append(self.collision_object(obj['name'], shape, dims, xyz))
        self.apply_scene(world=world)

    def attach_in_scene(self, obj, x, y):
        shape, dims, xyz = self.object_geometry(obj, x, y)
        aco = AttachedCollisionObject(link_name='tool_link', touch_links=TOUCH_LINKS,
                                      object=self.collision_object(obj['name'], shape, dims, xyz))
        self.apply_scene(attached=[aco])
        self.attached.add(obj['name'])

    def remove_from_scene(self, name, world=True):
        """SCENE REMOVAL: detach from the claw (only if attached) and/or delete from the world."""
        rm = self.collision_object(name, None, None, None, CollisionObject.REMOVE)
        if name in self.attached:
            self.apply_scene(attached=[AttachedCollisionObject(link_name='tool_link', object=rm)])
            self.attached.discard(name)
        if world:
            self.apply_scene(world=[rm])

    # ================================================================== GAZEBO HELPERS
    def gz_grasp(self, name, attach):
        """SIMULATED GRASP: create/remove the Gazebo fixed joint between claw and object (sent 3x for safety)."""
        pub = (self.attach_pub if attach else self.detach_pub)[name]
        for _ in range(3):
            pub.publish(Empty())
            time.sleep(0.05)

    def reset_scene_objects(self):
        """TRIAL RESET: teleport all objects to nominal (+ optional random) poses with one Gazebo service call."""
        tool = shutil.which('ign') or shutil.which('gz')
        expected, entries = {}, []
        for o in self.objects:
            x, y, z, yaw = o['pose']
            x += random.uniform(-self.randomize_xy, self.randomize_xy)
            y += random.uniform(-self.randomize_xy, self.randomize_xy)
            yaw += random.uniform(-self.randomize_yaw, self.randomize_yaw)
            expected[o['name']] = (x, y)
            entries.append(f'pose {{name: "{o["name"]}" position {{x: {x:.4f} y: {y:.4f} z: {z + 0.002:.4f}}} '
                           f'orientation {{z: {math.sin(yaw / 2):.5f} w: {math.cos(yaw / 2):.5f}}}}}')
        if tool:
            prefix = 'ignition' if tool.endswith('ign') else 'gz'
            cmd = [tool, 'service', '-s', f'/world/{self.world_name}/set_pose_vector', '--reqtype',
                   f'{prefix}.msgs.Pose_V', '--reptype', f'{prefix}.msgs.Boolean', '--timeout', '5000',
                   '--req', ' '.join(entries)]
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
            if 'true' not in out.stdout:
                self.get_logger().warn(f'Object reset may have failed: {out.stdout.strip()} {out.stderr.strip()}')
            self.sim_sleep(self.settle_time)
        else:
            self.get_logger().error('Neither "ign" nor "gz" CLI found - objects were not reset.')
        return expected

    # ================================================================== PERCEPTION
    def collect_detections(self):
        """DETECTION WINDOW: buffer fused detections, cluster them, keep objects seen in >=50% of messages."""
        with self.lock:
            self.det_buffer = {c: [] for c in self.det_buffer}
        self.collecting = True
        self.sim_sleep(self.detection_window)
        self.collecting = False
        result = {}
        with self.lock:
            for colour, msgs in self.det_buffer.items():
                clusters = []                       # [sum_x, sum_y, count]
                for x, y in (p for m in msgs for p in m):
                    for c in clusters:
                        if math.dist((c[0] / c[2], c[1] / c[2]), (x, y)) < 0.12:
                            c[0], c[1], c[2] = c[0] + x, c[1] + y, c[2] + 1
                            break
                    else:
                        clusters.append([x, y, 1])
                result[colour] = [(c[0] / c[2], c[1] / c[2]) for c in clusters if c[2] >= 0.5 * max(len(msgs), 1)]
        return result

    def associate(self, detections, expected):
        """DATA ASSOCIATION: same-colour detection nearest to each object's expected pose (unique, gated)."""
        pairs = sorted((math.dist(d, expected[o['name']]), o['name'], d)
                       for o in self.objects for d in detections.get(o['colour'], []))
        matched, used = {}, set()
        for dist, name, d in pairs:
            if dist <= self.association_threshold and name not in matched and d not in used:
                matched[name] = d
                used.add(d)
        return matched

    # ================================================================== ONE PICK-AND-PLACE CYCLE
    @staticmethod
    def new_stats():
        return {'planning_time_s': 0.0, 'motion_time_s': 0.0, 'path_length_rad': 0.0, 'grasp_clearance_m': 0.0}

    def tool_matrix(self):
        """TCP POSE from TF (world -> tool_link) as a 4x4 matrix: pure kinematics, no ground truth."""
        try:
            return tf_matrix(self.tf_buffer.lookup_transform('world', 'tool_link', rclpy.time.Time()).transform)
        except tf2_ros.TransformException as exc:
            self.get_logger().warn(f'TF world->tool_link unavailable: {exc}')
            raise StepFailed('tf')

    def pick_and_place(self, obj, x, y, stats, slot):
        """CYCLE: open -> pre-grasp -> grasp -> close+attach -> lift (verify) -> bin slot -> release."""
        name, bin_ = obj['name'], self.bins[obj['colour']]
        height = obj['size'][1] if obj['shape'] == 'cylinder' else obj['size'][2]
        z0 = self.truth.get(name, (0, 0, 0))[2]

        self.gripper(self.gripper_open, 'open')
        self.remove_from_scene(name)                                   # target may now be touched by the claw
        # GRASP HEIGHT FALLBACK: neighbours or the table can block the lowest claw pose; try higher ones.
        for i, clearance in enumerate([self.grasp_clearance] + list(self.grasp_fallbacks)):
            z_grasp = self.table_height + height + clearance
            try:
                self.move_tcp(x, y, z_grasp + self.approach_height, 'pregrasp', stats)
                self.move_tcp(x, y, z_grasp, 'grasp', stats)
                break
            except StepFailed:
                if i == len(self.grasp_fallbacks):
                    raise
                self.get_logger().info(f'{name}: retrying with grasp clearance {self.grasp_fallbacks[i]:.2f} m')
        stats['grasp_clearance_m'] = clearance
        self.gripper(self.gripper_grip, 'close')
        self.gz_grasp(name, attach=True)
        self.attach_in_scene(obj, x, y)
        # OBJECT IN TCP FRAME: where the held object sits relative to the claw (estimate + kinematics).
        obj_in_tool = np.linalg.inv(self.tool_matrix()) @ np.array([x, y, self.table_height + height / 2, 1.0])
        self.move_tcp(x, y, z_grasp + self.approach_height, 'lift', stats)
        self.sim_sleep(0.5)
        if name in self.truth and self.truth[name][2] - z0 < 0.05:     # object did not rise with the claw
            raise StepFailed('grasp_verify')
        # PLACE: go above the slot, predict where the hanging object is, then correct the TCP once so the
        # OBJECT (not the claw) ends up above its slot.
        goal = np.array([bin_['centre'][0] + slot[0], bin_['centre'][1] + slot[1]])
        self.move_tcp(*goal, self.place_height, 'transport', stats, tol=0.03)
        offset = goal - (self.tool_matrix() @ obj_in_tool)[:2]
        if np.linalg.norm(offset) > 0.02:
            tcp = self.tool_matrix()[:2, 3] + offset
            try:
                self.move_tcp(*tcp, self.place_height, 'place_correct', stats, tol=0.02)
            except StepFailed:
                self.get_logger().warn(f'{name}: place correction not possible, releasing at current pose')
        self.gz_grasp(name, attach=False)
        self.gripper(self.gripper_open, 'release')
        self.remove_from_scene(name)                                   # it now lies in the bin
        self.sim_sleep(self.settle_time)

    def in_bin(self, name, colour):
        """PLACEMENT CHECK (ground truth): object centre inside the bin's inner walls (3 cm thick) and no higher
        than 12 cm above the rim, so an object resting on another one inside the bin still counts."""
        if name not in self.truth:
            return None
        b, (x, y, z) = self.bins[colour], self.truth[name]
        return abs(x - b['centre'][0]) < b['size'][0] / 2 - 0.03 and abs(y - b['centre'][1]) < b['size'][1] / 2 - 0.03 \
            and z < b['base_z'] + b['size'][2] + 0.12

    # ================================================================== EXPERIMENT LOOP
    def run(self):
        for client, label in ((self.move_client, '/move_action'), (self.exec_client, '/execute_trajectory'),
                              (self.gripper_client, 'gripper controller')):
            self.get_logger().info(f'Waiting for {label} ...')
            if not client.wait_for_server(timeout_sec=180.0):
                self.get_logger().error(f'{label} not available - aborting.')
                return
        self.scene_client.wait_for_service(timeout_sec=60.0)

        for trial in range(1, self.trials + 1):
            self.get_logger().info(f'================ TRIAL {trial}/{self.trials} ================')
            for o in self.objects:                                       # nothing may stay attached
                self.gz_grasp(o['name'], attach=False)
            expected = self.reset_scene_objects() if (self.reset_objects or trial > 1) else \
                {o['name']: tuple(o['pose'][:2]) for o in self.objects}
            try:
                self.move_home()
            except StepFailed as exc:
                self.get_logger().error(f'Could not reach home pose ({exc}); continuing from current pose.')
            self.sim_sleep(1.0)

            # PERCEPTION: camera targets (or ground truth for the ablation study).
            if self.use_ground_truth:
                matched = {n: self.truth[n][:2] for n in expected if n in self.truth}
            else:
                matched = self.associate(self.collect_detections(), expected)
            self.get_logger().info(f'Localised {len(matched)}/{len(self.objects)} objects.')
            self.build_scene([(o, matched[o['name']]) for o in self.objects if o['name'] in matched])

            slots_used = {c: 0 for c in self.bins}
            for obj in self.objects:
                name = obj['name']
                truth = self.truth.get(name, (*expected[name], 0.0))
                det = matched.get(name)
                stats, stage = self.new_stats(), 'detection' if det is None else ''
                t0_sim, t0_wall = self.sim_now(), time.monotonic()
                if det is not None:
                    self.get_logger().info(f'--> {name}: target ({det[0]:.3f}, {det[1]:.3f}), '
                                           f'error {100 * math.dist(det, truth[:2]):.1f} cm')
                    try:
                        slot = BIN_SLOTS[slots_used[obj['colour']] % len(BIN_SLOTS)]
                        slots_used[obj['colour']] += 1
                        self.pick_and_place(obj, *det, stats, slot)
                    except StepFailed as exc:
                        stage = str(exc)
                        self.gz_grasp(name, attach=False)
                        self.remove_from_scene(name)
                        try:
                            self.gripper(self.gripper_open, 'recover_open')
                            self.move_home()
                        except StepFailed:
                            pass
                final = self.truth.get(name, ('', '', ''))                  # object pose after the attempt
                placed = self.in_bin(name, obj['colour']) if not stage else False
                if placed is False and not stage:
                    stage = 'place_verify'
                row = {'run_id': self.run_id, 'trial': trial, 'object': name, 'colour': obj['colour'],
                       'shape': obj['shape'], 'detected': det is not None,
                       'det_x': round(det[0], 4) if det else '', 'det_y': round(det[1], 4) if det else '',
                       'true_x': round(truth[0], 4), 'true_y': round(truth[1], 4),
                       'det_error_m': round(math.dist(det, truth[:2]), 4) if det else '',
                       'success': stage == '', 'failed_stage': stage, 'placed_in_bin': '' if placed is None else placed,
                       'final_x': round(final[0], 4) if final[0] != '' else '',
                       'final_y': round(final[1], 4) if final[1] != '' else '',
                       'final_z': round(final[2], 4) if final[2] != '' else '',
                       **{k: round(v, 3) for k, v in stats.items()},
                       'cycle_time_sim_s': round(self.sim_now() - t0_sim, 2),
                       'cycle_time_wall_s': round(time.monotonic() - t0_wall, 2),
                       'targets_source': 'ground_truth' if self.use_ground_truth else 'camera'}
                self.rows.append(row)
                self.write_row(row)
                self.get_logger().info(f'<-- {name}: {"SUCCESS" if row["success"] else "FAILED at " + stage}')
            try:
                self.move_home()
            except StepFailed:
                pass
        self.summary()

    # ================================================================== RESULTS
    def write_row(self, row):
        new = not self.csv_path.exists()
        with open(self.csv_path, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)

    def summary(self):
        n = len(self.rows)
        ok = sum(r['success'] for r in self.rows)
        errs = [r['det_error_m'] for r in self.rows if r['det_error_m'] != '']
        self.get_logger().info(
            f'RUN {self.run_id}: {ok}/{n} objects sorted correctly ({100 * ok / max(n, 1):.0f} %), '
            f'mean localisation error {100 * sum(errs) / max(len(errs), 1):.1f} cm. Results: {self.csv_path}')


def main():
    rclpy.init()
    node = PickPlaceExperiment()
    executor = MultiThreadedExecutor()           # callbacks run in a background thread while run() blocks
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
