#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""object_detector.py - two-camera colour detection and table-plane localisation.

Pipeline per camera frame:  RGB image -> HSV colour mask -> blobs -> bottom-centre pixel -> ray through the
pinhole model -> intersection with the table plane -> shift to the object centre -> world (x, y).
Every 0.2 s the detections of both cameras are fused (averaged per object) and published:
  /detected_objects            geometry_msgs/PoseArray  all objects (world frame)
  /detected_objects/blue|green geometry_msgs/PoseArray  objects of one colour (decides the target bin)
  /detected_objects/markers    visualization_msgs/MarkerArray for RViz
  /object_detection/image      sensor_msgs/Image  annotated left|right view for rqt_image_view
"""
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

# HSV COLOUR CLASSES (OpenCV ranges: H 0-179, S 0-255, V 0-255). Only these two colours are of interest;
# the brown table, grey platform and grey robot fall outside both ranges.
COLOUR_RANGES = {
    'blue': (np.array([95, 90, 50], np.uint8), np.array([135, 255, 255], np.uint8)),
    'green': (np.array([35, 65, 45], np.uint8), np.array([90, 255, 255], np.uint8)),
}
DRAW_BGR = {'blue': (255, 80, 0), 'green': (0, 200, 0)}
MARKER_RGB = {'blue': (0.1, 0.3, 1.0), 'green': (0.1, 0.9, 0.1)}


def decode_image(msg):
    """IMAGE DECODING: sensor_msgs/Image -> OpenCV BGR array without cv_bridge (handles row padding)."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}[msg.encoding.lower()]
    rows = np.frombuffer(msg.data, np.uint8)[:msg.height * msg.step].reshape(msg.height, msg.step)
    img = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR,
            'mono8': cv2.COLOR_GRAY2BGR}.get(msg.encoding.lower())
    return cv2.cvtColor(img, conv) if conv is not None else img.copy()


def quat_to_matrix(q):
    """QUATERNION -> ROTATION MATRIX (camera orientation in the world frame)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ObjectDetector(Node):

    def __init__(self):
        super().__init__('object_detector')
        # PARAMETERS (defaults tuned for 640x360 cameras; areas scale with pixel count).
        p = {'cameras': ['left_camera', 'right_camera'], 'target_frame': 'world', 'table_height': 0.48,
             'object_half_depth': 0.085,     # visible bottom edge -> object centre (m); tuned offline, ~2 cm mean error
             'min_area': 60.0, 'max_area': 8000.0, 'morphology_kernel': 3,
             'roi': [-0.9, 2.4, -0.8, 0.05],  # pick zone [xmin, xmax, ymin, ymax]; excludes bins and robot
             'fuse_radius': 0.12, 'max_age': 1.0, 'publish_rate': 5.0}
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)

        # TF: static world->camera transforms (looked up once, then cached).
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # PER-CAMERA STATE + SUBSCRIPTIONS (sensor-data QoS = best effort, never blocks the simulator).
        self.cams = {}
        for cam in self.cameras:
            self.cams[cam] = {'K': None, 'pose': None, 'dets': [], 'stamp': 0.0, 'frame': None}
            self.create_subscription(CameraInfo, f'/{cam}/camera_info',
                                     lambda m, c=cam: self.cams[c].__setitem__('K', np.array(m.k).reshape(3, 3)),
                                     qos_profile_sensor_data)
            self.create_subscription(Image, f'/{cam}/image_raw', lambda m, c=cam: self.image_cb(c, m),
                                     qos_profile_sensor_data)

        # PUBLISHERS
        self.pub_all = self.create_publisher(PoseArray, '/detected_objects', 10)
        self.pub_colour = {c: self.create_publisher(PoseArray, f'/detected_objects/{c}', 10) for c in COLOUR_RANGES}
        self.pub_markers = self.create_publisher(MarkerArray, '/detected_objects/markers', 10)
        self.pub_image = self.create_publisher(Image, '/object_detection/image', 5)
        self.create_timer(1.0 / self.publish_rate, self.fuse_and_publish)
        self.kernel = np.ones((self.morphology_kernel,) * 2, np.uint8)
        self.get_logger().info(f'Object detector running on cameras {self.cameras}.')

    # ------------------------------------------------------------------ SEGMENTATION
    def find_blobs(self, hsv):
        """COLOUR SEGMENTATION: threshold, clean with opening/closing, keep blobs within the area limits."""
        blobs = []
        for colour, (lo, hi) in COLOUR_RANGES.items():
            mask = cv2.morphologyEx(cv2.inRange(hsv, lo, hi), cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
            for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
                area = cv2.contourArea(c)
                if self.min_area <= area <= self.max_area:
                    blobs.append((colour, cv2.boundingRect(c), area))
        return blobs

    # ------------------------------------------------------------------ GEOMETRY
    def pixel_to_table(self, u, v, K, pose):
        """MONOCULAR LOCALISATION: back-project pixel (u, v) and intersect the ray with the table plane.

        Gazebo camera frame: +X forward, +Y left, +Z up, so pixel offsets map to (1, -(u-cx)/fx, -(v-cy)/fy).
        The bottom-centre pixel of a blob is the object's contact edge nearest the camera; the object centre
        lies object_half_depth further along the horizontal viewing direction.
        """
        origin, R = pose
        ray = R @ np.array([1.0, -(u - K[0, 2]) / K[0, 0], -(v - K[1, 2]) / K[1, 1]])
        if ray[2] > -1e-6:                       # ray parallel to / pointing away from the table
            return None
        point = origin + ray * (self.table_height - origin[2]) / ray[2]
        horiz = ray[:2] / np.linalg.norm(ray[:2])
        return point[:2] + self.object_half_depth * horiz

    def camera_pose(self, cam, frame_id):
        """CAMERA EXTRINSICS: cached world->camera transform from TF (static publisher)."""
        if self.cams[cam]['pose'] is None:
            try:
                t = self.tf_buffer.lookup_transform(self.target_frame, frame_id, rclpy.time.Time()).transform
            except tf2_ros.TransformException as exc:
                self.get_logger().warn(f'{cam}: TF not available yet ({exc})', throttle_duration_sec=5.0)
                return None
            self.cams[cam]['pose'] = (np.array([t.translation.x, t.translation.y, t.translation.z]),
                                      quat_to_matrix(t.rotation))
        return self.cams[cam]['pose']

    # ------------------------------------------------------------------ PER-CAMERA CALLBACK
    def image_cb(self, cam, msg):
        """IMAGE CALLBACK: detect blobs, localise them on the table, keep those inside the pick zone."""
        state = self.cams[cam]
        pose = self.camera_pose(cam, msg.header.frame_id or f'{cam}_link')
        if state['K'] is None or pose is None:
            return
        try:
            frame = decode_image(msg)
        except (KeyError, ValueError) as exc:
            self.get_logger().error(f'{cam}: cannot decode image ({exc})', throttle_duration_sec=5.0)
            return
        dets = []
        for colour, (x, y, w, h), area in self.find_blobs(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)):
            xy = self.pixel_to_table(x + w / 2.0, y + h - 1.0, state['K'], pose)
            inside = xy is not None and self.roi[0] <= xy[0] <= self.roi[1] and self.roi[2] <= xy[1] <= self.roi[3]
            col = DRAW_BGR[colour] if inside else (128, 128, 128)       # grey box = outside pick zone
            cv2.rectangle(frame, (x, y), (x + w, y + h), col, 2)
            if inside:
                dets.append((colour, xy))
                cv2.putText(frame, f'{colour} ({xy[0]:.2f},{xy[1]:.2f})', (x, max(12, y - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)
        cv2.putText(frame, cam, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        state.update(dets=dets, stamp=time.monotonic(), frame=frame)

    # ------------------------------------------------------------------ MULTI-CAMERA FUSION
    def fuse_and_publish(self):
        """SENSOR FUSION: merge same-colour detections from both cameras that lie within fuse_radius."""
        now = time.monotonic()
        fresh = [d for s in self.cams.values() if now - s['stamp'] < self.max_age for d in s['dets']]
        fused = {c: [] for c in COLOUR_RANGES}         # colour -> list of [sum_xy, count]
        for colour, xy in fresh:
            for cluster in fused[colour]:
                if np.linalg.norm(cluster[0] / cluster[1] - xy) < self.fuse_radius:
                    cluster[0] = cluster[0] + xy
                    cluster[1] += 1
                    break
            else:
                fused[colour].append([np.array(xy, float), 1])

        stamp = self.get_clock().now().to_msg()
        all_msg, markers = PoseArray(), MarkerArray()
        all_msg.header.stamp, all_msg.header.frame_id = stamp, self.target_frame
        markers.markers.append(Marker(action=Marker.DELETEALL))
        for colour, clusters in fused.items():
            msg = PoseArray()
            msg.header = all_msg.header
            for i, (s, n) in enumerate(clusters):
                pose = Pose()
                pose.position.x, pose.position.y = map(float, s / n)
                pose.position.z, pose.orientation.w = float(self.table_height), 1.0
                msg.poses.append(pose)
                m = Marker(type=Marker.SPHERE, action=Marker.ADD, id=len(markers.markers), ns=colour, pose=pose)
                m.header = all_msg.header
                m.scale.x = m.scale.y = m.scale.z = 0.08
                m.color.r, m.color.g, m.color.b = MARKER_RGB[colour]
                m.color.a = 0.9
                markers.markers.append(m)
            self.pub_colour[colour].publish(msg)
            all_msg.poses += msg.poses
        self.pub_all.publish(all_msg)
        self.pub_markers.publish(markers)
        self.publish_view()

    def publish_view(self):
        """ANNOTATED VIEW: left and right annotated frames side by side for rqt_image_view / RViz."""
        frames = [s['frame'] for s in self.cams.values() if s['frame'] is not None]
        if not frames:
            return
        h = min(f.shape[0] for f in frames)
        view = np.hstack([cv2.resize(f, (int(f.shape[1] * h / f.shape[0]), h)) for f in frames])
        out = Image(height=view.shape[0], width=view.shape[1], encoding='bgr8', step=view.shape[1] * 3,
                    data=view.tobytes())
        out.header.stamp, out.header.frame_id = self.get_clock().now().to_msg(), 'detection_view'
        self.pub_image.publish(out)


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
