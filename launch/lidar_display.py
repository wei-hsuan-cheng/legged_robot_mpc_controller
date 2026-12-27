#!/usr/bin/env python3
"""A visualization-only crop; perception continues to consume the original scan."""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def select_points(points, center, yaw, half_extent, voxel):
    """Match MuJoCo's heading-aligned crop and first-return world voxel selection."""
    delta = points - center
    c, s = math.cos(yaw), math.sin(yaw)
    x = c * delta[:, 0] + s * delta[:, 1]
    y = -s * delta[:, 0] + c * delta[:, 1]
    inside = (np.isfinite(points).all(axis=1) & (np.abs(x) <= half_extent)
              & (np.abs(y) <= half_extent) & (np.abs(delta[:, 2]) <= 1.0))
    selected = points[inside]
    if len(selected):
        cells = np.floor(selected / voxel).astype(np.int64)
        _, first = np.unique(cells, axis=0, return_index=True)
        selected = selected[np.sort(first)]
    return selected


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


class LidarDisplay(Node):
    def __init__(self):
        super().__init__('lidar_display')
        self.world = self.declare_parameter('world_frame', 'odom').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        self.half_extent = self.declare_parameter('half_extent', 0.7332).value
        self.voxel = self.declare_parameter('voxel', 0.05).value
        if self.half_extent <= 0 or self.voxel <= 0:
            raise ValueError('Display half_extent and voxel must be positive')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(
            PointCloud2, '/terrain/lidar/display', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            PointCloud2, '/livox/lidar', self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, cloud):
        if not self.publisher.get_subscription_count():
            return
        try:
            stamp = Time.from_msg(cloud.header.stamp)
            sensor = self.tf.lookup_transform(self.world, cloud.header.frame_id, stamp).transform
            base = self.tf.lookup_transform(self.world, self.base, stamp).transform
        except TransformException:
            return
        raw = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'))
        points = np.column_stack([raw[name].reshape(-1) for name in ('x', 'y', 'z')])
        translation = sensor.translation
        points = points @ rotation_matrix(sensor.rotation).T
        points += [translation.x, translation.y, translation.z]
        center = np.array([base.translation.x, base.translation.y, base.translation.z])
        q = base.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        points = select_points(points, center, yaw, self.half_extent, self.voxel)
        header = Header(stamp=cloud.header.stamp, frame_id=self.world)
        self.publisher.publish(point_cloud2.create_cloud_xyz32(header, points.astype(np.float32)))


def main():
    rclpy.init()
    node = LidarDisplay()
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
