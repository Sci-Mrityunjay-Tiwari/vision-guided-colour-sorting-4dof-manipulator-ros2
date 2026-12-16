#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""slider_control.py - drive the arm and claw from joint_state_publisher_gui sliders (manual jogging).

The GUI publishes desired angles on /joint_commands; this node forwards them as single-point trajectories
to the arm and gripper controllers.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM, GRIPPER = ['joint_1', 'joint_2', 'joint_3'], ['joint_4']


class SliderControl(Node):

    def __init__(self):
        super().__init__('slider_control')
        # PUBLISHERS: topic interface of the JointTrajectoryControllers (no action feedback needed for jogging).
        self.arm_pub = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 10)
        self.gripper_pub = self.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 10)
        self.create_subscription(JointState, 'joint_commands', self.slider_cb, 10)
        self.get_logger().info('Slider control started.')

    def slider_cb(self, msg):
        """FORWARDING: pick joints by NAME (the GUI's joint order is not guaranteed) and send 0.5 s moves."""
        cmd = dict(zip(msg.name, msg.position))
        for pub, joints in ((self.arm_pub, ARM), (self.gripper_pub, GRIPPER)):
            if all(j in cmd for j in joints):
                point = JointTrajectoryPoint(positions=[cmd[j] for j in joints])
                point.time_from_start.nanosec = 500_000_000
                pub.publish(JointTrajectory(joint_names=joints, points=[point]))


def main():
    rclpy.init()
    node = SliderControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
