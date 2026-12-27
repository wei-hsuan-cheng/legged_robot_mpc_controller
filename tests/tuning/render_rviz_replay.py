#!/usr/bin/env python3
"""Render RViz frames of a recorded run, one per video frame, for stacking with render_upkie_video.py.

usage: render_rviz_replay.py BAG LABELS.json OUT_DIR [--rviz CONFIG] [--fps 30] [--display :1] [--settle 0.12]
                             [--joints PREFIX_replay.json] [--terrain-mjcf FILE]

BAG is a ros2 bag of /tf, /tf_static, /robot_description and the MPC's /performance_visualization markers (record with
--use-sim-time). LABELS.json gives the time window (start, end; tests/upkie_demo.py writes it); the frames are the same
sim times render_upkie_video.py renders: start + k / fps. For each frame the script publishes /clock, the latest TF of
every transform group and the latest message of every marker topic up to that time, waits for RViz to draw, and grabs
RViz's render area with xwd into OUT_DIR/rviz_%05d.png. RViz runs on DISPLAY (a real or virtual X display) with
config/rviz/upkie_video.rviz by default, whose side camera follows the base like render_upkie_video.py --follow.
robot_state_publisher throttles the recorded link TF to 20 Hz, which lags fast leg motion; --joints instead runs a
robot_state_publisher here and feeds it the joint angles render_upkie_video.py uses (wb_id_walk_test --record-joints,
interpolated at each frame), so both rows show the same leg pose; the base pose still comes from the recorded TF.
--terrain-mjcf draws the boxes of a MuJoCo terrain module (generate_upkie_course.py) on /terrain_markers (world frame,
config/rviz/pineapple_video.rviz's Terrain display): the MPC has no terrain map, so RViz would show none.
Run in the sourced workspace (rclpy, rosbag2_py, cv2, xwininfo, xwd).
"""
import argparse
import json
import os
import tempfile
from pathlib import Path
import re
import signal
import struct
import subprocess
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[2]


def read_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id=""), ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    messages = {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == "/clock":
            continue
        messages.setdefault(topic, []).append((stamp * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return types, messages


def terrain_markers(path):
    """The box geoms of a MuJoCo terrain module as RViz markers in the world frame (bodies only translate, as
    generate_upkie_course.py writes them; euler in radians, MuJoCo's intrinsic x-y-z). RViz lights faces from the
    camera, so a top face seen from the side renders almost black: the faces are half transparent and the edges are
    drawn as (unlit) lines."""
    def axis(i, angle):
        q = np.zeros(4)
        q[0], q[1 + i] = np.cos(angle / 2), np.sin(angle / 2)
        return q

    def multiply(a, b):
        w1, v1, w2, v2 = a[0], a[1:], b[0], b[1:]
        return np.concatenate([[w1 * w2 - v1 @ v2], w1 * v2 + w2 * v1 + np.cross(v1, v2)])

    def rotation(q):
        w, x, y, z = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    vector = lambda element, key, default: np.array([float(v) for v in element.get(key, default).split()])
    signs = [np.array([a, b, c]) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    edges = [(i, j) for i in range(8) for j in range(i + 1, 8) if np.sum(signs[i] != signs[j]) == 1]
    markers, outline = MarkerArray(), Marker()
    outline.header.frame_id = "world"
    outline.ns, outline.type, outline.scale.x = "terrain_edges", Marker.LINE_LIST, 0.006
    outline.color.r, outline.color.g, outline.color.b, outline.color.a = 0.25, 0.27, 0.32, 1.0
    outline.pose.orientation.w = 1.0
    for element in ET.parse(path).getroot().find("worldbody"):
        offset = vector(element, "pos", "0 0 0") if element.tag == "body" else np.zeros(3)
        for geom in ([element] if element.tag == "geom" else element.iter("geom")):
            if geom.get("type") != "box":
                continue
            marker = Marker()
            marker.header.frame_id = "world"
            marker.ns, marker.id, marker.type = "terrain", len(markers.markers), Marker.CUBE
            position = vector(geom, "pos", "0 0 0") + offset
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, position)
            euler = vector(geom, "euler", "0 0 0")
            q = multiply(multiply(axis(0, euler[0]), axis(1, euler[1])), axis(2, euler[2]))
            orientation = marker.pose.orientation
            orientation.w, orientation.x, orientation.y, orientation.z = map(float, q)
            size = vector(geom, "size", "0.1 0.1 0.1")
            marker.scale.x, marker.scale.y, marker.scale.z = map(float, 2 * size)
            r, g, b, _ = 0.75 * vector(geom, "rgba", "1 1 1 1")
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = float(r), float(g), float(b), 0.45
            markers.markers.append(marker)
            corners = [position + rotation(q) @ (sign * size) for sign in signs]
            for i, j in edges:
                for corner in (corners[i], corners[j]):
                    point = Point()
                    point.x, point.y, point.z = map(float, corner)
                    outline.points.append(point)
    if outline.points:
        outline.id = len(markers.markers)
        markers.markers.append(outline)
    return markers


def xwd_image(window, display):
    data = subprocess.run(["xwd", "-silent", "-display", display, "-id", window], capture_output=True, check=True).stdout
    header = struct.unpack(">25I", data[:100])
    size, width, height, line, colors = header[0], header[4], header[5], header[12], header[19]
    pixels = np.frombuffer(data[size + colors * 12:size + colors * 12 + line * height], dtype=np.uint8)
    return pixels.reshape(height, line)[:, :width * 4].reshape(height, width, 4)[:, :, :3]


def render_window(display, timeout=60.0):
    """RViz's 3D render area: the largest rviz2 window that is not the main window."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        tree = subprocess.run(["xwininfo", "-root", "-tree", "-display", display], capture_output=True, text=True).stdout
        found = [(int(w) * int(h), wid, int(w), int(h)) for wid, name, w, h in
                 re.findall(r'(0x[0-9a-f]+) "([^"]*)": \("rviz2" "rviz2"\)\s+(\d+)x(\d+)', tree) if " - RViz" not in name]
        if found:
            _, wid, width, height = max(found)
            if width > 200 and height > 200:
                return wid, width, height
        time.sleep(1.0)
    raise RuntimeError("no RViz render window found")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path)
    parser.add_argument("labels", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--rviz", type=Path, default=ROOT / "config/rviz/upkie_video.rviz")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--display", default=os.environ.get("DISPLAY", ":1"))
    parser.add_argument("--settle", type=float, default=0.12, help="wait for RViz to draw each frame [s]")
    parser.add_argument("--joints", type=Path, help="replay JSON whose joint angles drive the robot model (see above)")
    parser.add_argument("--terrain-mjcf", type=Path, help="MuJoCo terrain module to draw (see above)")
    args = parser.parse_args()
    labels = json.loads(args.labels.read_text())
    start, end = labels["start"], labels["end"]
    frames = int(round((end - start) * args.fps))
    args.out.mkdir(parents=True, exist_ok=True)

    types, messages = read_bag(args.bag)
    print("bag topics:", {topic: len(entries) for topic, entries in messages.items()}, flush=True)
    rclpy.init()
    node = rclpy.create_node("rviz_replay")
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {topic: node.create_publisher(get_message(types[topic]), topic,
                                               latched if topic in ("/robot_description", "/tf_static") or "Trajectory" in topic
                                               else QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
                  for topic in messages}
    clock = node.create_publisher(Clock, "/clock", 10)
    # Latched with depth 1: one message each, so the static transforms (world -> odom, the IMU, ...) are merged.
    for _, message in messages.get("/robot_description", [])[-1:]:
        publishers["/robot_description"].publish(message)
    if messages.get("/tf_static"):
        static = messages["/tf_static"][0][1]
        static.transforms = [t for _, message in messages["/tf_static"] for t in message.transforms]
        publishers["/tf_static"].publish(static)
    if args.terrain_mjcf:
        terrain = node.create_publisher(MarkerArray, "/terrain_markers", latched)
        terrain.publish(terrain_markers(args.terrain_mjcf))
    # TF arrives in groups (the estimator's odom -> base, robot_state_publisher's links, ground truth): keep the latest
    # message of each group; markers: the latest message of each topic.
    joints = json.loads(args.joints.read_text()) if args.joints else None
    if joints:
        names, joint_times = joints[0]["names"], np.array([sample["time"] for sample in joints])
        joint_positions = np.array([sample["q"] for sample in joints])
        description = messages["/robot_description"][-1][1].data
        movable = set(re.findall(r'<joint name="[^"]+" type="(?:revolute|continuous|prismatic)">.*?<child link="([^"]+)"',
                                 description, re.S))
        joint_state = node.create_publisher(JointState, "/joint_states", 10)
    streams = {}
    for stamp, message in messages.get("/tf", []):
        key = ("/tf", tuple(sorted(t.child_frame_id for t in message.transforms)))
        if joints and set(key[1]) <= movable:
            continue  # the leg links come from the robot_state_publisher started below
        streams.setdefault(key, []).append((stamp, message))
    for topic in messages:
        if topic.startswith(("/performance_visualization/", "/terrain/")):
            streams[(topic, ())] = messages[topic]
    cursors = {key: -1 for key in streams}

    # cv2 points Qt at its own plugins; RViz must use the system Qt.
    env = {key: value for key, value in os.environ.items() if not key.startswith("QT_")}
    env["DISPLAY"] = args.display
    rviz_log = open(args.out / "rviz.log", "w")
    helpers = []
    if joints:
        urdf = tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False)
        urdf.write(description)
        urdf.close()
        helpers.append(subprocess.Popen(
            ["ros2", "run", "robot_state_publisher", "robot_state_publisher", urdf.name, "--ros-args",
             "-p", "use_sim_time:=true", "-p", "publish_frequency:=1000.0"], env=env, stdout=rviz_log,
            stderr=subprocess.STDOUT, start_new_session=True))
    rviz = subprocess.Popen(["rviz2", "-d", str(args.rviz), "--ros-args", "-p", "use_sim_time:=true"], env=env,
                            stdout=rviz_log, stderr=subprocess.STDOUT)
    try:
        window, width, height = render_window(args.display)
        print(f"RViz render area {width}x{height} (window {window})", flush=True)
        (args.out / "rviz_size.json").write_text(json.dumps(dict(width=width, height=height)) + "\n")
        time.sleep(5.0)  # robot model and meshes load
        # Pre-roll: with only the first frame's state published, RViz draws its first frame without the link
        # transforms (a white, unposed model). Feed it the half second before the window first (distinct stamps).
        for k in range(-int(0.5 * args.fps), frames + 1):
            t = start + k / args.fps
            message = Clock()
            message.clock.sec, message.clock.nanosec = int(t), int((t - int(t)) * 1e9)
            clock.publish(message)
            if joints:
                state = JointState()
                state.header.stamp = message.clock
                state.name = names
                state.position = [float(np.interp(t, joint_times, joint_positions[:, j])) for j in range(len(names))]
                joint_state.publish(state)
            for key, entries in streams.items():
                i = cursors[key]
                while i + 1 < len(entries) and entries[i + 1][0] <= t:
                    i += 1
                if i != cursors[key] and i >= 0:
                    publishers[key[0]].publish(entries[i][1])
                    cursors[key] = i
            rclpy.spin_once(node, timeout_sec=0.0)
            if k < 0:
                time.sleep(0.1)
                continue
            time.sleep(args.settle if k else 2.0)
            cv2.imwrite(str(args.out / f"rviz_{k:05d}.png"), xwd_image(window, args.display))
            if k % 150 == 0:
                print(f"frame {k}/{frames}  t={t:.2f}", flush=True)
    finally:
        for helper in helpers:  # `ros2 run` does not pass signals on to the node it starts
            os.killpg(helper.pid, signal.SIGINT)
        rviz.terminate()
        node.destroy_node()
        rclpy.shutdown()
    print("wrote", frames + 1, "frames to", args.out)


if __name__ == "__main__":
    main()
