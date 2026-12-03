#!/usr/bin/env python3
"""ROS 2 ArUco Treasure Hunt controller.

Image-based visual servoing + odometry-closed-loop turns. Intended as a configurable
course-assignment baseline; verify topic names and camera signs on the supplied robot.
"""
import math
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TreasureHuntNode(Node):
    def __init__(self):
        super().__init__('aruco_treasure_hunt')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('marker_image_topic', '/marker_image')
        self.declare_parameter('status_topic', '/treasure_hunt/status')
        self.declare_parameter('marker_size_m', 0.20)
        self.declare_parameter('target_marker_side_px', 166.0)
        self.declare_parameter('sim_reference_fx_px', 320.0)
        self.declare_parameter('scale_target_with_focal_length', True)
        self.declare_parameter('linear_speed', 0.20)
        self.declare_parameter('search_speed', 0.08)
        self.declare_parameter('max_angular_speed', 0.45)
        self.declare_parameter('angular_gain', 0.0025)
        self.declare_parameter('linear_gain', 0.0015)
        self.declare_parameter('pixel_tolerance', 18.0)
        self.declare_parameter('marker_size_tolerance_px', 10.0)
        self.declare_parameter('yaw_tolerance_rad', 0.04)
        self.declare_parameter('turn_timeout_sec', 12.0)
        self.declare_parameter('forward_search_when_lost', True)
        self.declare_parameter('annotate_all_detections', True)

        p = self.get_parameter
        self.marker_size_m = float(p('marker_size_m').value)
        self.target_side_px = float(p('target_marker_side_px').value)
        self.sim_fx = float(p('sim_reference_fx_px').value)
        self.scale_target = bool(p('scale_target_with_focal_length').value)
        self.linear_speed = float(p('linear_speed').value)
        self.search_speed = float(p('search_speed').value)
        self.max_angular = float(p('max_angular_speed').value)
        self.k_angular = float(p('angular_gain').value)
        self.k_linear = float(p('linear_gain').value)
        self.pixel_tolerance = float(p('pixel_tolerance').value)
        self.size_tolerance = float(p('marker_size_tolerance_px').value)
        self.yaw_tolerance = float(p('yaw_tolerance_rad').value)
        self.turn_timeout = float(p('turn_timeout_sec').value)
        self.forward_when_lost = bool(p('forward_search_when_lost').value)
        self.annotate_all = bool(p('annotate_all_detections').value)

        self.bridge = CvBridge()
        self.cmd_pub = self.create_publisher(Twist, str(p('cmd_vel_topic').value), 10)
        self.annotated_pub = self.create_publisher(Image, str(p('marker_image_topic').value), 10)
        self.status_pub = self.create_publisher(String, str(p('status_topic').value), 10)
        self.image_sub = self.create_subscription(Image, str(p('image_topic').value), self.image_cb, 10)
        self.info_sub = self.create_subscription(CameraInfo, str(p('camera_info_topic').value), self.info_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, str(p('odom_topic').value), self.odom_cb, 20)

        self.fx: Optional[float] = None
        self.yaw: Optional[float] = None
        self.latest_image: Optional[np.ndarray] = None
        self.detections: Dict[int, Tuple[float, float, float, np.ndarray]] = {}
        self.used_ids = set()
        self.state = 'SEARCH'
        self.active_id: Optional[int] = None
        self.turn_target: Optional[float] = None
        self.pending_turn_id: Optional[int] = None
        self.turn_started: Optional[float] = None
        self.last_status = ''
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
        try:
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, cv2.aruco.DetectorParameters())
        except AttributeError:  # OpenCV 4.6 API used by some ROS images
            self.detector = None
            self.detector_params = cv2.aruco.DetectorParameters_create()
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('ArUco Treasure Hunt ready. State=SEARCH; dictionary=DICT_ARUCO_ORIGINAL')

    def publish_status(self, text: str):
        if text != self.last_status:
            msg = String(); msg.data = text; self.status_pub.publish(msg)
            self.get_logger().info(text)
            self.last_status = text

    def stop(self):
        self.cmd_pub.publish(Twist())

    def info_cb(self, msg: CameraInfo):
        if len(msg.k) > 0 and msg.k[0] > 0:
            self.fx = float(msg.k[0])

    def odom_cb(self, msg: Odometry):
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'Could not convert image: {exc}')
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.detector_params)
        found: Dict[int, Tuple[float, float, float, np.ndarray]] = {}
        if ids is not None:
            for corner, raw_id in zip(corners, ids.flatten()):
                marker_id = int(raw_id)
                pts = corner.reshape(4, 2)
                center_x = float(np.mean(pts[:, 0]))
                side = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
                center_y = float(np.mean(pts[:, 1]))
                found[marker_id] = (center_x, side, center_y, pts.astype(np.int32))
                if self.annotate_all:
                    cv2.polylines(frame, [pts.astype(np.int32)], True, (0, 255, 0), 2)
                    cv2.putText(frame, f'ID {marker_id}', (int(center_x), int(center_y)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        self.latest_image = frame
        self.detections = found
        try:
            out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            out.header = msg.header
            self.annotated_pub.publish(out)
        except Exception as exc:
            self.get_logger().warning(f'Could not publish annotated image: {exc}')

    def desired_side(self) -> float:
        if self.scale_target and self.fx and self.sim_fx > 0:
            return self.target_side_px * self.fx / self.sim_fx
        return self.target_side_px

    def choose_marker(self) -> Optional[int]:
        # The assignment's instructions are associated with IDs 1..4. Ignore completed IDs.
        candidates = [i for i in self.detections if i not in self.used_ids and i in (1, 2, 3, 4)]
        if not candidates:
            return None
        # Prefer the largest visible marker (usually the nearest one).
        return max(candidates, key=lambda i: self.detections[i][1])

    def control_loop(self):
        cmd = Twist()
        if self.state == 'DONE':
            self.stop(); self.publish_status('TREASURE FOUND — stopped at marker 4'); return
        if self.state in ('SEARCH', 'ALIGN', 'APPROACH') and self.latest_image is None:
            self.stop(); self.publish_status('Waiting for camera image'); return
        if self.state in ('SEARCH', 'ALIGN', 'APPROACH'):
            if self.state == 'SEARCH':
                marker_id = self.choose_marker()
                if marker_id is None:
                    if self.forward_when_lost:
                        cmd.linear.x = self.search_speed
                    self.cmd_pub.publish(cmd)
                    self.publish_status('SEARCH: moving slowly forward for an unused marker')
                    return
                self.active_id = marker_id
                self.state = 'ALIGN'
                self.publish_status(f'Marker {marker_id} detected; ALIGN')

            if self.active_id is None or self.active_id not in self.detections:
                # Stop when the marker disappears; do not drive blindly forward.
                self.stop()
                self.state = 'SEARCH'
                self.active_id = None
                self.publish_status('Marker lost; stopped and returning to SEARCH')
                return

            cx, side, _, _ = self.detections[self.active_id]
            width = self.latest_image.shape[1]
            image_center = width / 2.0
            pixel_error = cx - image_center
            if self.state == 'ALIGN':
                if abs(pixel_error) > self.pixel_tolerance:
                    # Assignment formula: omega = -k_omega * (u - cx).
                    cmd.angular.z = float(np.clip(-self.k_angular * pixel_error, -self.max_angular, self.max_angular))
                    self.cmd_pub.publish(cmd)
                    self.publish_status(f'ALIGN: marker {self.active_id}, pixel error {pixel_error:.1f}px')
                    return
                self.state = 'APPROACH'
                self.publish_status(f'Marker {self.active_id} centered; APPROACH')

            if self.state == 'APPROACH':
                target = self.desired_side()
                size_error = target - side
                if size_error > self.size_tolerance:
                    # Apparent marker size grows as distance decreases.
                    cmd.linear.x = float(np.clip(self.k_linear * size_error, 0.025, self.linear_speed))
                    cmd.angular.z = float(np.clip(-self.k_angular * pixel_error, -self.max_angular, self.max_angular))
                    self.cmd_pub.publish(cmd)
                    self.publish_status(f'APPROACH: marker {self.active_id}, side {side:.1f}/{target:.1f}px')
                    return
                self.stop()
                reached_id = self.active_id
                self.used_ids.add(reached_id)
                self.active_id = None
                if reached_id == 4:
                    self.state = 'DONE'
                    self.publish_status('TREASURE FOUND — marker 4 reached')
                    return
                # ID 1: right 90°; ID 2: 180°; ID 3: left 90°.
                turn = {1: -math.pi / 2.0, 2: math.pi, 3: math.pi / 2.0}[reached_id]
                if self.yaw is None:
                    self.pending_turn_id = reached_id
                    self.state = 'WAIT_ODOM'
                    self.publish_status(f'Marker {reached_id} reached; waiting for odometry before turning')
                    return
                self.turn_target = wrap_angle(self.yaw + turn)
                self.turn_started = self.get_clock().now().nanoseconds / 1e9
                self.state = 'TURN'
                self.publish_status(f'Marker {reached_id} reached; turning {math.degrees(turn):.0f} degrees')
                return

        if self.state == 'WAIT_ODOM':
            self.stop()
            if self.yaw is not None and self.active_id is None:
                # Recover which marker triggered the turn from the most recently used non-terminal ID.
                last_id = self.pending_turn_id
                if last_id in (1, 2, 3):
                    turn = {1: -math.pi / 2.0, 2: math.pi, 3: math.pi / 2.0}[last_id]
                    self.turn_target = wrap_angle(self.yaw + turn)
                    self.turn_started = self.get_clock().now().nanoseconds / 1e9
                    self.state = 'TURN'
                    self.pending_turn_id = None
            return

        if self.state == 'TURN':
            if self.yaw is None or self.turn_target is None:
                self.stop(); self.publish_status('TURN: waiting for odometry'); return
            error = wrap_angle(self.turn_target - self.yaw)
            now = self.get_clock().now().nanoseconds / 1e9
            if abs(error) <= self.yaw_tolerance:
                self.stop(); self.state = 'SEARCH'; self.turn_target = None
                self.publish_status('Turn complete; SEARCH for next marker'); return
            if self.turn_started is not None and now - self.turn_started > self.turn_timeout:
                self.stop(); self.state = 'SEARCH'; self.turn_target = None
                self.publish_status('Turn timed out; stopped and returning to SEARCH (check odometry/topic/sign)'); return
            cmd.angular.z = float(np.clip(1.2 * error, -self.max_angular, self.max_angular))
            self.cmd_pub.publish(cmd)
            self.publish_status(f'TURN: heading error {math.degrees(error):.1f} degrees')
            return


def main(args=None):
    rclpy.init(args=args)
    node = TreasureHuntNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
