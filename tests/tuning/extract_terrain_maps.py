#!/usr/bin/env python3
"""Extract recorded terrain maps and the estimated base pose from a perception bag into one .npz.

Runs where rosbag2_py is available (the ROS container). terrain_map_quality.py then compares the maps with the
scene's ground truth on a machine with MuJoCo.

  python3 extract_terrain_maps.py <bag dir> <out.npz> [--topic /terrain/elevation_map/visualization]
"""

import argparse

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from grid_map_msgs.msg import GridMap
from tf2_msgs.msg import TFMessage


def layer(message, name):
    """One layer as rows x cols, cell (0, 0) at the map's +x/+y corner (grid_map's default start index)."""
    k = message.layers.index(name)
    data = message.data[k]
    cols, rows = data.layout.dim[0].size, data.layout.dim[1].size
    a = np.asarray(data.data, dtype=np.float32).reshape(cols, rows).T  # column-major storage
    return np.roll(np.roll(a, -message.outer_start_index, axis=0), -message.inner_start_index, axis=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("output")
    parser.add_argument("--topic", default="/terrain/elevation_map/visualization")
    parser.add_argument("--odom", default="odom")
    parser.add_argument("--base", default="base_link")
    args = parser.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[args.topic, "/tf"]))
    maps, poses = [], []
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == "/tf":
            for t in deserialize_message(raw, TFMessage).transforms:
                if t.header.frame_id == args.odom and t.child_frame_id == args.base:
                    p, q = t.transform.translation, t.transform.rotation
                    stamp = t.header.stamp.sec + 1e-9 * t.header.stamp.nanosec
                    poses.append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            continue
        m = deserialize_message(raw, GridMap)
        if m.header.frame_id != args.odom:
            continue
        stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        entry = {"stamp": stamp, "resolution": m.info.resolution,
                 "center": (m.info.pose.position.x, m.info.pose.position.y),
                 "length": (m.info.length_x, m.info.length_y), "elevation": layer(m, "elevation")}
        for name in ("plane_classification", "segmentation", "known", "variance"):
            if name in m.layers:
                entry[name] = layer(m, name)
        maps.append(entry)
    if not maps:
        raise SystemExit(f"no {args.topic} maps in the {args.odom} frame")
    shape = maps[0]["elevation"].shape
    maps = [m for m in maps if m["elevation"].shape == shape]
    out = {"stamps": np.array([m["stamp"] for m in maps]),
           "resolution": maps[0]["resolution"],
           "centers": np.array([m["center"] for m in maps]),
           "length": np.array(maps[0]["length"]),
           "estimated_pose": np.array(sorted(poses))}
    for name in ("elevation", "plane_classification", "segmentation", "known", "variance"):
        if all(name in m for m in maps):
            out[name] = np.stack([m[name] for m in maps])
    np.savez_compressed(args.output, **out)
    print(f"{len(maps)} maps {shape}, {len(poses)} poses -> {args.output}")


if __name__ == "__main__":
    main()
