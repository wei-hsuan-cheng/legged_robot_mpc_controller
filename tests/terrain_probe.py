"""Perception evidence alongside the existing joint/base/solver trial logs."""

import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from grid_map_msgs.msg import GridMap
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class TerrainProbe:
    def __init__(self, node, record_lidar=False):
        self.node = node
        self.rows = []
        self.clouds = 0
        self.points = 0
        self.last_cloud = float("nan")
        self.record_lidar = record_lidar
        self.frames = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(PointCloud2, "/livox/lidar", self.cloud, qos)
        # reliable like the MPC's subscription: best effort drops many of these large maps
        node.create_subscription(GridMap, "/terrain/elevation_map/filtered", self.map,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def cloud(self, message):
        self.clouds += 1
        self.points += message.width * message.height
        self.last_cloud = message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec
        if self.record_lidar:
            points = point_cloud2.read_points(message, field_names=["x", "y", "z", "timestamp"])
            xyz = np.column_stack([points[name] for name in ("x", "y", "z")]).astype(np.float32)
            keep = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) <= 6.0)
            dt = (points["timestamp"][keep] * 1e-9 - self.last_cloud).astype(np.float32)
            self.frames.append((self.last_cloud, xyz[keep], dt))

    def map(self, message):
        layers = {name: np.asarray(data.data) for name, data in zip(message.layers, message.data)}
        if not {"elevation", "known", "segmentation"} <= layers.keys():
            return
        valid = np.isfinite(layers["elevation"]) & (layers["known"] > 0.5)
        stamp = message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec
        height = layers["elevation"][valid]
        labels = layers["segmentation"][valid]
        # The harness clock is wall time; GT supplies a simulation-time receipt clock for diagnostics only.
        lag = self.node.gt[0] - stamp if self.node.gt is not None else float("nan")
        self.rows.append((stamp, lag, self.clouds, self.points, valid.mean(),
                          np.nanmin(height) if height.size else float("nan"),
                          np.nanmax(height) if height.size else float("nan"),
                          len(np.unique(labels[labels > 0]))))

    def save(self, prefix):
        with Path(str(prefix) + "_perception.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("stamp", "map_age", "cloud_frames", "cloud_points", "known_fraction",
                             "min_height", "max_height", "planar_regions"))
            writer.writerows(self.rows)
        if self.frames:
            xacro = Path(__file__).resolve().parents[1] / "description/urdf/robots/pineapple/pineapple.ros2_control.xacro"
            sensor = ET.parse(xacro).find(".//sensor[@name='mid360_lidar']")
            params = {p.get("name"): p.text for p in sensor.findall("param")}
            np.savez_compressed(str(prefix) + "_lidar.npz", params=json.dumps(params),
                                xyz=np.concatenate([f[1] for f in self.frames]),
                                dt=np.concatenate([f[2] for f in self.frames]),
                                t0=np.array([f[0] for f in self.frames]),
                                first=np.r_[0, np.cumsum([len(f[1]) for f in self.frames])])
