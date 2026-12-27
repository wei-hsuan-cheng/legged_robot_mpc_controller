#!/usr/bin/env python3
"""Replay recorded Mid-360 scans and estimated poses through the perception nodes, without physics or the MPC.

Inputs from one recorded run (wb_id_walk_test.py --record-lidar, and extract_terrain_maps.py on its bag):
  <run>/run_lidar.npz   scans in the sensor frame with per-point times
  <run>/maps.npz        estimated odom -> base_link poses (the KF's, as the mapper saw them)
The elevation_mapping and plane_segmentation nodes run with the package's terrain_perception.yaml and any --set
overrides, in their own ROS domain; this script publishes /clock, /tf, /tf_static and /livox/lidar frame by frame,
waits for each filtered map and saves the maps for terrain_map_quality.py and terrain_gait_replay.

  python3 perception_replay.py <run dir> <out.npz> [--set elevation_mapping.fusion.variance_growth=2e-4 ...]
"""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from grid_map_msgs.msg import GridMap
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[2]
LAYERS = ("elevation", "segmentation", "plane_classification", "known", "variance")


def stamp(t):
    return Time(sec=int(np.floor(t)), nanosec=int(round((t - np.floor(t)) * 1e9)) % 1000000000)


def transform(t, parent, child, p, q):
    m = TransformStamped()
    m.header.stamp = stamp(t)
    m.header.frame_id, m.child_frame_id = parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, p)
    (m.transform.rotation.x, m.transform.rotation.y,
     m.transform.rotation.z, m.transform.rotation.w) = map(float, q)
    return m


def cloud(t0, xyz, times):
    n = len(xyz)
    data = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("timestamp", "<f8")])
    data["x"], data["y"], data["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    data["timestamp"] = times * 1e9
    m = PointCloud2()
    m.header.stamp = stamp(t0)
    m.header.frame_id = "mid360_link"
    m.height, m.width = 1, n
    m.fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name="timestamp", offset=12, datatype=PointField.FLOAT64, count=1)]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 20, 20 * n, True
    m.data = data.tobytes()
    return m


def layer(message, name):
    k = message.layers.index(name)
    d = message.data[k]
    cols, rows = d.layout.dim[0].size, d.layout.dim[1].size
    a = np.asarray(d.data, dtype=np.float32).reshape(cols, rows).T
    return np.roll(np.roll(a, -message.outer_start_index, axis=0), -message.inner_start_index, axis=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--params", type=Path, default=ROOT / "config/pineapple/terrain_perception.yaml")
    parser.add_argument("--set", action="append", default=[], help="node.param=value, e.g. "
                        "elevation_mapping.fusion.variance_growth=2e-4")
    parser.add_argument("--every", type=int, default=2, help="Save every n-th map")
    parser.add_argument("--domain", type=int, default=77)
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--end", type=float, default=float("inf"))
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    with np.load(args.run / "run_lidar.npz", allow_pickle=True) as data:  # decompress each array once
        lidar = {key: data[key] for key in ("xyz", "dt", "t0", "first")}
    poses = np.load(args.run / "maps.npz")["estimated_pose"]
    overrides = {"elevation_mapping": [], "plane_segmentation": []}
    for item in args.set:
        key, value = item.split("=", 1)
        node, name = key.split(".", 1)
        overrides[node] += ["-p", f"{name}:={value}"]
    logs, nodes = [], []
    for node, executable in (("elevation_mapping", "elevation_mapping_node"),
                             ("plane_segmentation", "plane_segmentation_node")):
        log = open(args.output.with_suffix(f".{node}.log"), "w")
        logs.append(log)
        nodes.append(subprocess.Popen(["ros2", "run", "legged_robot_mpc_controller", executable, "--ros-args",
                                       "--params-file", str(args.params), "-p", "use_sim_time:=true",
                                       *overrides[node]], stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True))
    try:
        replay(args, lidar, poses)
    finally:
        for process in nodes:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
        for log in logs:
            log.close()


def replay(args, lidar, poses):
    rclpy.init()
    node = rclpy.create_node("perception_replay", parameter_overrides=[])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    clock = node.create_publisher(Clock, "/clock", 10)
    tf = node.create_publisher(TFMessage, "/tf", 100)
    tf_static = node.create_publisher(TFMessage, "/tf_static", latched)
    scans = node.create_publisher(PointCloud2, "/livox/lidar",
                                  QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    received = {}

    def on_map(message):
        received[message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec] = message
    node.create_subscription(GridMap, "/terrain/elevation_map/filtered", on_map,
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
    # base_link -> mid360_link, the URDF's mid360_link_joint
    half = 0.5 * 0.174532925
    rx = np.array([1.0, 0.0, 0.0, 0.0])  # roll pi as (x, y, z, w)
    ry = np.array([0.0, np.sin(half), 0.0, np.cos(half)])

    def multiply(a, b):  # (x, y, z, w) quaternions, a * b
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                         aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])
    q_mount = multiply(ry, rx)  # URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll)
    tf_static.publish(TFMessage(transforms=[transform(0.0, "base_link", "mid360_link", (0.14, 0.0, 0.25), q_mount)]))

    t0s, first = lidar["t0"], lidar["first"]
    saved = {"stamps": [], "centers": []}
    for name in LAYERS:
        saved[name] = []
    resolution = length = None
    published = 0
    deadline = time.time() + 30
    while time.time() < deadline and node.count_subscribers("/livox/lidar") == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(1.0)
    frames = [k for k in range(len(t0s)) if args.start <= t0s[k] <= args.end and np.isfinite(t0s[k])]
    started = time.time()
    for n, k in enumerate(frames):
        t0 = float(t0s[k])
        xyz = lidar["xyz"][first[k]:first[k + 1]]
        times = t0 + lidar["dt"][first[k]:first[k + 1]].astype(np.float64)
        horizon = max(t0, float(times.max()) if times.size else t0) + 0.02
        batch = []
        while published < len(poses) and poses[published, 0] <= horizon:
            p = poses[published]
            batch.append(transform(p[0], "odom", "base_link", p[1:4], p[4:8]))
            published += 1
        if batch:
            tf.publish(TFMessage(transforms=batch))
        clock.publish(Clock(clock=stamp(horizon)))
        rclpy.spin_once(node, timeout_sec=0.0)
        scans.publish(cloud(t0, xyz, times))
        wait = time.time() + 3.0
        while time.time() < wait and not any(abs(s - t0) < 1e-6 for s in received):
            rclpy.spin_once(node, timeout_sec=0.01)
        match = [s for s in received if abs(s - t0) < 1e-6]
        if not match:
            print(f"frame {k} at {t0:.2f} s: no map", flush=True)
            continue
        message = received.pop(match[0])
        received.clear()
        if args.verbose:
            print(f"frame {k}: map after {time.time() - (wait - 3.0):.3f} s", flush=True)
        if n % args.every:
            continue
        resolution = message.info.resolution
        length = (message.info.length_x, message.info.length_y)
        saved["stamps"].append(t0)
        saved["centers"].append((message.info.pose.position.x, message.info.pose.position.y))
        for name in LAYERS:
            saved[name].append(layer(message, name) if name in message.layers else
                               np.full_like(layer(message, "elevation"), np.nan))
        if n % 100 == 0:
            print(f"{n}/{len(frames)} frames, t = {t0:.1f} s, {time.time() - started:.0f} s", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    np.savez_compressed(args.output, stamps=np.array(saved["stamps"]), centers=np.array(saved["centers"]),
                        resolution=resolution, length=np.array(length), estimated_pose=poses,
                        **{name: np.stack(saved[name]) for name in LAYERS})
    print(f"{len(saved['stamps'])} maps -> {args.output}")


if __name__ == "__main__":
    main()
