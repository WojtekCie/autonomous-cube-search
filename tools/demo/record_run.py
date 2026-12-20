#!/usr/bin/env python3
"""Krok 1 filmu: zapis przebiegu (prawdziwa poza robota z Gazebo, detekcje, obraz z kamery,
lidar i postep akcji /search_cubes). Nie wplywa na przebieg, tylko slucha topikow.

Uruchamiac w kontenerze obok symulacji i cube_search.launch.py, przed search_client:
    python3 record_run.py <katalog wyjsciowy>
Zapisuje <katalog>/run.npz oraz <katalog>/camera/*.jpg i konczy sie razem z akcja.
"""
import math
import os
import sys
import threading

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from cv_bridge import CvBridge
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

from cube_search.geometry import yaw_from_quat
from cube_search_interfaces.action import SearchCubes
from cube_search_interfaces.msg import CubeDetectionArray

FINISHED = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
TAIL = 3.0  # [s] symulacji zapisywane jeszcze po zakonczeniu akcji


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class RunRecorder(Node):
    def __init__(self, out_dir):
        super().__init__('run_recorder',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out_dir = out_dir
        os.makedirs(os.path.join(out_dir, 'camera'), exist_ok=True)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.gt, self.camera_pose, self.detections = [], [], []
        self.image_t, self.scan_t, self.scans = [], [], []
        self.feedback = []
        self.t_start = self.t_end = None

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(CubeDetectionArray, '/cube_search/detections',
                                 self._on_detections, 20)
        self.create_subscription(Image, '/cube_search/debug_image', self._on_image, 5)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(SearchCubes.Impl.FeedbackMessage,
                                 '/search_cubes/_action/feedback', self._on_feedback, 10)
        self.create_subscription(GoalStatusArray, '/search_cubes/_action/status',
                                 self._on_status, latched)
        self.gz_node = GzNode()  # gz-transport bezposrednio, jak w pose_error_logger
        if not self.gz_node.subscribe(Pose_V, '/world/default/dynamic_pose/info', self._on_pose):
            raise RuntimeError('brak subskrypcji pozy z Gazebo')
        self.get_logger().info(f'Zapis przebiegu -> {out_dir}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def finished(self):
        return self.t_end is not None and self.now() > self.t_end + TAIL

    # ------------------------------------------------------------ dane
    def _on_pose(self, msg):
        poses = {p.name: p for p in msg.pose}
        robot = poses.get('waffle')
        if robot is None:
            return
        # kola obracaja sie wokol osi y ramki robota
        wheels = [2.0 * math.atan2(poses[n].orientation.y, poses[n].orientation.w)
                  if n in poses else 0.0 for n in ('wheel_left_link', 'wheel_right_link')]
        p, q = robot.position, robot.orientation
        row = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
               p.x, p.y, p.z, q.x, q.y, q.z, q.w, *wheels)
        with self.lock:  # callback z watku gz-transport
            self.gt.append(row)

    def _on_detections(self, msg):
        t, c = seconds(msg.header.stamp), msg.camera_pose
        q = c.orientation
        self.camera_pose.append((t, c.position.x, c.position.y,
                                 yaw_from_quat(q.x, q.y, q.z, q.w)))
        for d in msg.detections:
            self.detections.append((t, d.id, d.position.x, d.position.y, d.position.z,
                                    d.distance))

    def _on_image(self, msg):
        name = os.path.join(self.out_dir, 'camera', f'{len(self.image_t):05d}.jpg')
        cv2.imwrite(name, self.bridge.imgmsg_to_cv2(msg, 'bgr8'),
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        self.image_t.append(seconds(msg.header.stamp))

    def _on_scan(self, msg):
        self.scan_t.append(seconds(msg.header.stamp))
        self.scans.append(np.asarray(msg.ranges, dtype=np.float32))

    def _on_feedback(self, msg):
        f = msg.feedback
        self.feedback.append((self.now(), f.coverage, len(f.found_ids)))

    def _on_status(self, msg):
        for s in msg.status_list:
            if self.t_start is None and s.status == GoalStatus.STATUS_EXECUTING:
                self.t_start = self.now()
                self.get_logger().info(f'Start akcji, t = {self.t_start:.1f} s')
            elif self.t_start is not None and self.t_end is None and s.status in FINISHED:
                self.t_end = self.now()
                self.get_logger().info(f'Koniec akcji, t = {self.t_end:.1f} s')

    def save(self):
        with self.lock:
            gt = np.array(self.gt, dtype=float).reshape(-1, 10)
        path = os.path.join(self.out_dir, 'run.npz')
        np.savez_compressed(
            path, gt=gt,
            camera_pose=np.array(self.camera_pose, dtype=float).reshape(-1, 4),
            detections=np.array(self.detections, dtype=float).reshape(-1, 6),
            image_t=np.array(self.image_t), scan_t=np.array(self.scan_t),
            scans=np.array(self.scans, dtype=np.float32),
            feedback=np.array(self.feedback, dtype=float).reshape(-1, 3),
            t_start=self.t_start or np.nan, t_end=self.t_end or np.nan)
        print(f'{path}: {len(gt)} poz, {len(self.camera_pose)} klatek detektora, '
              f'{len(self.detections)} detekcji, {len(self.image_t)} obrazow', flush=True)


def main():
    rclpy.init()
    node = RunRecorder(sys.argv[1])
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
