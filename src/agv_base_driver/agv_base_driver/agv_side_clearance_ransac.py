#!/usr/bin/env python3
"""Measure left/right truck-wall clearance from a fused Livox PointCloud2.

Assumptions for the user's verified dual-MID360 setup:
  * frame is the common `livox_frame` after the two lidar extrinsics are set;
  * vehicle forward = +X, left = -Y, up = +Z;
  * .143 sees the left wall (-Y); .110 sees the right wall (+Y).

The node fits one vertical plane per side with RANSAC, then reports:
  left_lidar_to_left_wall_m, right_lidar_to_right_wall_m,
  truck_width_m, lateral_offset_m, centre_to_left_wall_m,
  centre_to_right_wall_m

Run (on the RK3576):
  source ~/ws_livox/install/setup.bash
  python3 agv_side_clearance_ransac.py

Inspect output:
  ros2 topic echo /agv/side_clearance
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32MultiArray


@dataclass
class Plane:
    normal: np.ndarray  # unit vector
    d: float
    center: np.ndarray
    inliers: int


def plane_from_three(points: np.ndarray) -> Optional[Tuple[np.ndarray, float]]:
    """Return a unit plane normal and d for three points, or None if collinear."""
    normal = np.cross(points[1] - points[0], points[2] - points[0])
    length = np.linalg.norm(normal)
    if length < 1e-8:
        return None
    normal /= length
    return normal, -float(np.dot(normal, points[0]))


def refine_plane(points: np.ndarray) -> Plane:
    """Least-squares plane refinement using SVD."""
    center = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points - center, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    return Plane(normal=normal, d=-float(np.dot(normal, center)),
                 center=center, inliers=len(points))


def ransac_vertical_wall(points: np.ndarray, lateral_index: int,
                         iterations: int, threshold: float,
                         min_lateral_normal: float) -> Optional[Plane]:
    """Fit a near-vertical side wall whose normal mainly points along Y."""
    if len(points) < 30:
        return None

    rng = np.random.default_rng()
    best_mask = None
    best_count = 0

    for _ in range(iterations):
        sample = points[rng.choice(len(points), 3, replace=False)]
        candidate = plane_from_three(sample)
        if candidate is None:
            continue
        normal, d = candidate

        # A truck side wall is vertical: its normal must almost align with Y.
        if abs(normal[lateral_index]) < min_lateral_normal:
            continue

        distances = np.abs(points @ normal + d)
        mask = distances < threshold
        count = int(mask.sum())
        if count > best_count:
            best_count = count
            best_mask = mask

    if best_mask is None or best_count < 30:
        return None

    # Refit, then compute a final inlier set against the refined plane.
    plane = refine_plane(points[best_mask])
    distances = np.abs(points @ plane.normal + plane.d)
    final_points = points[distances < threshold]
    if len(final_points) < 30:
        return None
    return refine_plane(final_points)


class SideClearanceNode(Node):
    def __init__(self):
        super().__init__('agv_side_clearance_ransac')

        # ROI. Start broad, then narrow x/z ranges if a door frame is selected.
        self.declare_parameter('topic', '/livox/lidar')
        self.declare_parameter('x_min', -1.0)       # forward/backward ROI, m
        self.declare_parameter('x_max', 1.0)
        self.declare_parameter('z_min', 0.25)       # removes floor, m
        self.declare_parameter('z_max', 1.80)
        # Verified extrinsic: .143 (left) is y=-0.860 m from .110 (right).
        self.declare_parameter('left_y_min', -4.00)   # .143 / left wall (-Y)
        self.declare_parameter('left_y_max', -0.35)
        self.declare_parameter('right_y_min', 0.35)   # .110 / right wall (+Y)
        self.declare_parameter('right_y_max', 4.00)

        self.declare_parameter('ransac_iterations', 300)
        self.declare_parameter('inlier_threshold_m', 0.035)
        self.declare_parameter('min_lateral_normal', 0.90)

        # Verified JSON uses .110 as common-frame origin and .143 at y=-0.860.
        # Thus AGV centreline is initially y=-0.430 m in livox_frame.
        self.declare_parameter('reference_x', 0.0)
        self.declare_parameter('reference_y', -0.430)
        self.declare_parameter('reference_z', 0.80)
        # The two LiDAR optical centres in the verified common livox_frame.
        self.declare_parameter('left_lidar_x', 0.0)    # .143
        self.declare_parameter('left_lidar_y', -0.860)
        self.declare_parameter('left_lidar_z', 0.0)
        self.declare_parameter('right_lidar_x', 0.0)   # .110 / frame origin
        self.declare_parameter('right_lidar_y', 0.0)
        self.declare_parameter('right_lidar_z', 0.0)

        self.publisher = self.create_publisher(Float32MultiArray,
                                                '/agv/side_clearance', 10)
        topic = self.get_parameter('topic').value
        self.subscription = self.create_subscription(PointCloud2, topic,
                                                     self.cloud_callback, 10)
        self.last_log_time = self.get_clock().now()
        # Driver publishes the two lidars alternately on one topic. Keep the
        # most recent valid plane from each side instead of requiring both
        # walls in a single PointCloud2 message.
        self.last_left: Optional[Plane] = None
        self.last_right: Optional[Plane] = None
        self.get_logger().info(
            f'Listening to {topic}. Expected frame: vehicle +X forward, -Y left, +Z up.')

    def param(self, name):
        return self.get_parameter(name).value

    def cloud_callback(self, msg: PointCloud2):
        # ROS 2 Jazzy returns a structured NumPy array here (x/y/z named
        # fields), whereas older releases returned an iterator of tuples.
        raw_points = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if isinstance(raw_points, np.ndarray) and raw_points.dtype.names:
            if len(raw_points) == 0:
                return
            xyz = np.column_stack((raw_points['x'], raw_points['y'],
                                   raw_points['z'])).astype(np.float64)
        else:
            xyz = np.asarray(list(raw_points), dtype=np.float64)
        if xyz.size == 0:
            return
        xyz = xyz.reshape((-1, 3))

        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]

        common = ((xyz[:, 0] >= self.param('x_min')) &
                  (xyz[:, 0] <= self.param('x_max')) &
                  (xyz[:, 2] >= self.param('z_min')) &
                  (xyz[:, 2] <= self.param('z_max')))
        left_points = xyz[common &
                          (xyz[:, 1] >= self.param('left_y_min')) &
                          (xyz[:, 1] <= self.param('left_y_max'))]
        right_points = xyz[common &
                           (xyz[:, 1] >= self.param('right_y_min')) &
                           (xyz[:, 1] <= self.param('right_y_max'))]

        if len(left_points) >= 30:
            left = ransac_vertical_wall(
                left_points, 1, self.param('ransac_iterations'),
                self.param('inlier_threshold_m'), self.param('min_lateral_normal'))
            if left is not None:
                self.last_left = left

        if len(right_points) >= 30:
            right = ransac_vertical_wall(
                right_points, 1, self.param('ransac_iterations'),
                self.param('inlier_threshold_m'), self.param('min_lateral_normal'))
            if right is not None:
                self.last_right = right

        if self.last_left is None or self.last_right is None:
            return

        left = self.last_left
        right = self.last_right

        ref = np.array([self.param('reference_x'), self.param('reference_y'),
                        self.param('reference_z')], dtype=np.float64)
        centre_to_left = abs(float(np.dot(left.normal, ref) + left.d))
        centre_to_right = abs(float(np.dot(right.normal, ref) + right.d))

        left_lidar = np.array([self.param('left_lidar_x'),
                               self.param('left_lidar_y'),
                               self.param('left_lidar_z')], dtype=np.float64)
        right_lidar = np.array([self.param('right_lidar_x'),
                                self.param('right_lidar_y'),
                                self.param('right_lidar_z')], dtype=np.float64)
        left_lidar_to_wall = abs(float(np.dot(left.normal, left_lidar) + left.d))
        right_lidar_to_wall = abs(float(np.dot(right.normal, right_lidar) + right.d))

        # For nearly parallel opposing walls, their two distances from a point
        # between them add to the wall-to-wall width.
        width = centre_to_left + centre_to_right
        offset = 0.5 * (centre_to_right - centre_to_left)

        result = Float32MultiArray()
        result.data = [float(left_lidar_to_wall), float(right_lidar_to_wall),
                       float(width), float(offset), float(centre_to_left),
                       float(centre_to_right), float(left.inliers),
                       float(right.inliers)]
        self.publisher.publish(result)

        self.get_logger().info(
            'left_lidar=%.3f m, right_lidar=%.3f m, width=%.3f m, '
            'offset=%.3f m (centre L/R=%.3f/%.3f, inliers L/R=%d/%d)' %
            (left_lidar_to_wall, right_lidar_to_wall, width, offset,
             centre_to_left, centre_to_right,
             left.inliers, right.inliers))


def main():
    rclpy.init()
    node = SideClearanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
