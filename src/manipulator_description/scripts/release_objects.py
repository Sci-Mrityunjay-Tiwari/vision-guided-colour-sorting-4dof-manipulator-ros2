#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""release_objects.py - detach every object from the claw right after the robot spawns.

Gazebo's DetachableJoint system creates its fixed joint as soon as the robot appears, which would glue all six
objects to the arm. This node publishes a 'detach' command for each object a few times (to survive the bridge
start-up delay) and then exits.
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty


def main():
    rclpy.init()
    node = Node('release_objects')
    objects = node.declare_parameter('objects', ['']).value
    repeats = node.declare_parameter('repeats', 5).value

    # PUBLISHERS: one per object, matching the ROS->Gazebo bridge topics.
    pubs = [node.create_publisher(Empty, f'/manipulator/{o}/detach', 10) for o in objects if o]

    # WAIT FOR BRIDGE: messages sent before the bridge subscribes would be lost.
    deadline = time.monotonic() + 30.0
    while rclpy.ok() and time.monotonic() < deadline and not all(p.get_subscription_count() for p in pubs):
        rclpy.spin_once(node, timeout_sec=0.2)

    # RELEASE: repeated detach requests (Gazebo ignores a detach for an already-free object).
    for _ in range(repeats):
        for p in pubs:
            p.publish(Empty())
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.5)
    node.get_logger().info(f'Released {len(pubs)} objects from the claw.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
