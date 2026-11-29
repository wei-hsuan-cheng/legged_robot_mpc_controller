#!/usr/bin/env python3
"""Exercise Square stand-up, held Triangle one-shot jumps, release/retrigger and Square sit-down.

Run in an isolated ROS domain from the sourced workspace:
  ROS_DOMAIN_ID=204 python3 tests/pineapple_jump_cycle_test.py --prefix /tmp/pineapple_jump_buttons
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import types

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
import yaml

from upkie_posture_cycle_test import CONTROLLER, Probe
from mujoco_scene import write_scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default="/tmp/pineapple_jump_buttons")
    parser.add_argument("--cycles", type=int, default=3)
    args = parser.parse_args()
    prefix = Path(args.prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    root = Path(__file__).resolve().parents[1]
    params = yaml.safe_load((root / "config/pineapple/ros2_controllers.yaml").read_text())[CONTROLLER[1:]]["ros__parameters"]
    scene = write_scene(str(prefix) + ".xml", robot="pineapple", terrain="none")
    launch = ["ros2", "launch", "legged_robot_mpc_controller", "robot.launch.py", "robot_name:=pineapple",
              "mpc_freq:=200", "rviz:=false", "mujoco_headless:=true", "base_command_device:=none",
              "mujoco_model_file:=" + str(scene)]
    process, probe, estimates = None, None, []
    result = dict(verdict="FAIL", jumps=[])
    rclpy.init()
    try:
        with Path(str(prefix) + ".log").open("w") as log:
            process = subprocess.Popen(launch, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe = Probe(reference=params["ocs2"]["reference"])
            probe.joy_jump = False
            # The estimated base, which the controller's checks read (GT is in the replay).
            probe.create_subscription(
                Odometry, "/humanoid/state_estimate/odom",
                lambda m: estimates.append([probe.get_clock().now().nanoseconds * 1e-9, probe.phase,
                                            m.pose.pose.position.z, m.twist.twist.linear.x]),
                QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT))
            probe.teleop = subprocess.Popen([
                "ros2", "run", "legged_robot_teleop", "base_twist", "--ros-args",
                "-p", "joy_topic:=/codex/upkie/joy", "-p", "posture_controller:=" + CONTROLLER,
                "-p", "reference_height:=0.36", "-p", "minimum_height:=0.25", "-p", "maximum_height:=0.44",
                "-p", "gait_topic:=/humanoid/gait_command", "-p", "gait_hold:=jump"], start_new_session=True)

            def joy_command(self, vx=0.0, yaw=0.0):
                message = Joy()
                message.axes = [0.0, vx, yaw, 0.0, -self.joy_pressure, 0.0]
                message.buttons = [0]*15
                message.buttons[2] = int(self.joy_posture)
                message.buttons[3] = int(self.joy_jump)
                self.joy_publisher.publish(message)

            probe.command = types.MethodType(joy_command, probe)
            probe.wait("idle", 240)
            probe.pump(4)
            probe.toggle_posture()
            probe.wait("locomotion")
            probe.pump(4)
            probe.joy_pressure = 1.0
            probe.pump(.3)
            # A foot-clearance jump keeps the base low (apexRise); analyze_pineapple_jump.py scores its tire clearance.
            jump = params["ocs2"]["reference"]["jump"]
            min_rise = 0.8 * jump["apexRise"] if jump.get("footClearance", 0.0) > 0.0 else 0.30
            for cycle in range(args.cycles):
                start = len(probe.samples)
                z0 = probe.gt.pose.pose.position.z
                probe.joy_jump = True
                probe.pump(6 if cycle == 0 else 4)
                assert probe.phase == "locomotion", "Jump lost balance"
                samples = probe.samples[start:]
                rise = max(s["position"][2] for s in samples) - z0
                tilt = max(s["tilt"] for s in samples)
                assert rise >= min_rise, f"Jump {cycle+1}: base rise {rise:.3f} m < {min_rise:.2f} m"
                assert tilt < .3, f"Jump {cycle+1}: excessive tilt {tilt:.3f} rad"
                result["jumps"].append(dict(base_rise_m=rise, max_tilt_rad=tilt))
                probe.joy_jump = False
                probe.pump(2)
            probe.joy_pressure = 0.0
            probe.toggle_posture()
            probe.wait("idle")
            probe.pump(3)
        log_text = Path(str(prefix) + ".log").read_text()
        result["jump_requests_started"] = log_text.count("[Jump] start=")
        assert result["jump_requests_started"] == args.cycles, "Holding/releasing Triangle retriggered or lost a jump"
        result["verdict"] = "PASS"
    finally:
        if probe is not None:
            result["transitions"] = probe.transitions
            Path(str(prefix) + "_replay.json").write_text(json.dumps(probe.samples))
            Path(str(prefix) + "_estimate.json").write_text(json.dumps(estimates))
            if probe.teleop is not None:
                os.killpg(probe.teleop.pid, signal.SIGINT)
                try:
                    probe.teleop.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(probe.teleop.pid, signal.SIGKILL)
                    probe.teleop.wait()
            probe.destroy_node()
        if process is not None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        Path(str(prefix) + ".json").write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2), flush=True)
        rclpy.shutdown()


if __name__ == "__main__":
    main()
