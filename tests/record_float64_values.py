#!/usr/bin/env python3
"""Record a control_msgs/Float64Values topic to CSV until SIGINT or SIGTERM.

A process of its own, so a 1 kHz broadcaster is not throttled by a test's control loop. The header is the given
interface names; the broadcaster's latched ~/names (Keys) is checked against them when it arrives.
"""

import argparse
import csv
import json
from pathlib import Path
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from control_msgs.msg import Float64Values, Keys


class Recorder(Node):
    def __init__(self, topic, names, writer):
        super().__init__("float64_values_recorder")
        self.names = names
        self.writer = writer
        self.rows = 0
        self.dropped = 0
        self.keys = None
        self.create_subscription(Float64Values, topic, self.observe, QoSProfile(
            depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
        names_topic = topic.rsplit("/", 1)[0] + "/names"
        self.create_subscription(Keys, names_topic, self.observe_keys, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def observe_keys(self, msg):
        self.keys = list(msg.keys)

    def observe(self, msg):
        if len(msg.values) != len(self.names):
            self.dropped += 1
            return
        self.writer.writerow((msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec, *msg.values))
        self.rows += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True)
    parser.add_argument("--names-file", type=Path, required=True, help="JSON list of the interface names, in order")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    names = json.loads(args.names_file.read_text())
    stop = {"now": False}

    def request_stop(*_):
        stop["now"] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with args.output.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["time", *names])
        node = Recorder(args.topic, names, writer)
        while not stop["now"]:
            rclpy.spin_once(node, timeout_sec=0.05)
        summary = dict(rows=node.rows, dropped_wrong_size=node.dropped, keys_received=node.keys is not None,
                       keys_match=node.keys == names if node.keys is not None else None)
        node.destroy_node()
    rclpy.try_shutdown()
    print(json.dumps(summary), flush=True)
    if summary["keys_match"] is False:
        print(f"recorded names differ from the broadcaster's: {node.keys}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
