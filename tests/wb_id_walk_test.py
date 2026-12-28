#!/usr/bin/env python3
"""Headless, simulation-time WB-ID walking regression on obstacle-free ground.

Run from a sourced workspace. Each run owns and cleans up its launch process
group, records odometry to CSV, and saves the launch log and a JSON verdict.
Commands are specified in m/s (vx/vy) or rad/s (yaw) and normalized using the tested configuration.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from ocs2_msgs.msg import WalkingVelocityCommand, MpcTargets, MpcTargetTrajectories, MpcState, MpcInput
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from mujoco_scene import write_scene

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
from push_recovery_test import FEEDBACK_TOPIC, WrenchPublisher, WrenchSequence
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger


CONTROLLER = "humanoid_whole_body_inverse_dynamics_mpc_controller"


def attitude(q):
    return (
        math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
        math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


class Probe(Node):
    def __init__(self, writer, record_joints=False, record_tracking=False, record_estimate=False):
        super().__init__("wb_id_walk_probe")
        self.gt = None
        self.last_wall = time.monotonic()
        self.phase = "startup"
        self.writer = writer
        self.samples = []
        self.walk_samples = []
        self.joints = None
        self.estimate = None
        self.replay = []
        self.wrenches = []
        self.tracking_names = []
        self.tracking_rows = []
        self.solver_names = []
        self.solver_rows = []
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(WalkingVelocityCommand, "/humanoid/walking_velocity_command", qos)
        self.create_subscription(Odometry, "/mujoco/ground_truth/odom", self.observe, qos)
        self.create_subscription(WrenchStamped, FEEDBACK_TOPIC, self.observe_wrench, qos)
        if record_joints:
            self.create_subscription(JointState, "/joint_states", self.observe_joints, qos)
        if record_joints or record_estimate:
            self.create_subscription(Odometry, "/humanoid/state_estimate/odom", self.observe_estimate, qos)
        if record_tracking:
            # Match the existing latched metadata publisher; high-rate data stays best effort.
            names_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "/" + CONTROLLER + "/tracking_names", self.observe_tracking_names, names_qos)
            self.create_subscription(Float64MultiArray, "/" + CONTROLLER + "/tracking", self.observe_tracking, qos)
            self.create_subscription(String, "/" + CONTROLLER + "/solver_names", self.observe_solver_names, names_qos)
            self.create_subscription(Float64MultiArray, "/" + CONTROLLER + "/solver", self.observe_solver, qos)

    def observe_solver_names(self, msg):
        self.solver_names = msg.data.split(",")

    def observe_solver(self, msg):
        if self.solver_names and len(msg.data) == len(self.solver_names):
            self.solver_rows.append((self.phase, *msg.data))

    def observe_tracking_names(self, msg):
        self.tracking_names = msg.data.split(",")

    def observe_tracking(self, msg):
        if self.tracking_names and len(msg.data) == len(self.tracking_names):
            self.tracking_rows.append((self.phase, *msg.data))

    def observe_wrench(self, msg):
        f, t = msg.wrench.force, msg.wrench.torque
        self.wrenches.append((msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec,
                              msg.header.frame_id, f.x, f.y, f.z, t.x, t.y, t.z))

    def observe_estimate(self, msg):
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        self.estimate = dict(time=msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec, position=[p.x, p.y, p.z],
                             rpy=attitude(q), linear=[v.x, v.y, v.z], angular=[w.x, w.y, w.z])

    def observe_joints(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.joints = (list(msg.name), list(msg.position), list(msg.velocity), list(msg.effort), stamp)
        # A matching joint message can arrive just after odometry; repair recent pairs.
        for sample in self.replay[-5:]:
            if abs(stamp - sample["time"]) < abs(sample["joint_time"] - sample["time"]):
                sample.update(names=self.joints[0], q=self.joints[1], v=self.joints[2],
                              effort=self.joints[3], joint_time=stamp)

    def observe(self, msg):
        self.last_wall = time.monotonic()
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        roll, pitch, yaw = attitude(msg.pose.pose.orientation)
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.gt = (stamp, p.x, p.y, p.z, roll, pitch, yaw, v.x, v.y, v.z, msg.twist.twist.angular.z)
        self.writer.writerow((self.phase, *self.gt))
        if self.joints is not None:
            q = msg.pose.pose.orientation
            self.replay.append(dict(phase=self.phase, time=stamp, position=[p.x, p.y, p.z],
                                    quaternion_wxyz=[q.w, q.x, q.y, q.z], names=self.joints[0],
                                    q=self.joints[1], v=self.joints[2], effort=self.joints[3],
                                    joint_time=self.joints[4],
                                    estimate=self.estimate))
        if self.phase != "startup":
            self.samples.append(self.gt)
        if self.phase == "walk":
            self.walk_samples.append(self.gt)

    def command(self, vx, vy, height, yaw=0.0):
        msg = WalkingVelocityCommand()
        msg.linear_velocity_x = vx
        msg.linear_velocity_y = vy
        msg.desired_pelvis_height = height
        msg.angular_velocity_z = yaw
        self.publisher.publish(msg)


def line_hold_pose(probe, source):
    """(x, y, yaw) the operator steers by: the robot's own estimate, or GT when GT drives the controller."""
    if source == "state_estimator":
        return None if probe.estimate is None else (*probe.estimate["position"][:2], probe.estimate["rpy"][2])
    return None if probe.gt is None else (probe.gt[1], probe.gt[2], probe.gt[6])


def line_hold_yaw_rate(pose, origin, frame_yaw, limit, heading_gain=2.0, lateral_gain=2.0, max_rate=0.6):
    """Yaw rate that steers forward driving back onto the line through origin along its command-frame heading."""
    heading0 = origin[2] + frame_yaw
    lateral = -(pose[0] - origin[0]) * math.sin(heading0) + (pose[1] - origin[1]) * math.cos(heading0)
    heading_error = math.remainder(pose[2] - origin[2], 2 * math.pi)
    rate = -heading_gain * (heading_error + math.atan(lateral_gain * lateral))
    return max(-min(max_rate, limit), min(min(max_rate, limit), rate))


def position_hold_speed(pose, hold, origin, frame_yaw, gain=2.0, max_speed=0.3):
    """Forward speed that drives back to `hold` along the line through origin (an operator holding a slope)."""
    heading0 = origin[2] + frame_yaw
    error = (hold[0] - pose[0]) * math.cos(heading0) + (hold[1] - pose[1]) * math.sin(heading0)
    return max(-max_speed, min(max_speed, gain * error))


def override(params, schema, entries, parser):
    """Applies KEY=JSON entries (dotted keys) to a controller's parameters; a key absent from the YAML must be
    declared in the controller's parameter schema."""
    for entry in entries:
        key, value = entry.split("=", 1)
        parent, declared = params, schema
        parts = key.split(".")
        for part in parts:
            declared = declared.get(part) if isinstance(declared, dict) else None
        if not (isinstance(declared, dict) and "type" in declared):
            declared = None
        for part in parts[:-1]:
            if part not in parent and declared is not None:
                parent[part] = {}
            parent = parent[part]
        if parts[-1] not in parent and declared is None:
            parser.error(f"Unknown parameter: {key}")
        parent[parts[-1]] = json.loads(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--axis", choices=["vx", "vy", "yaw"], default="vx")
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--hold", type=float, default=25.0)
    parser.add_argument("--ramp", type=float, default=3.0)
    parser.add_argument("--settle", type=float, default=5.0)
    parser.add_argument("--rest", type=float, default=5.0)
    parser.add_argument("--height", type=float, help="Override YAML nominal pelvis height [m]")
    parser.add_argument("--height-sequence", type=json.loads, default=[],
                        help='Height steps after takeover: [[seconds, height_m], ...]; permits --speed 0')
    parser.add_argument("--gait-sequence", type=json.loads, default=[],
                        help='Gait requests after takeover on /humanoid/gait_command: [[seconds, "template"], ...]; '
                             '"" returns to the velocity ladder; permits --speed 0')
    parser.add_argument("--command-sequence", type=json.loads, default=[],
                        help='Joystick-style commands after takeover: [[seconds, vx m/s, yaw rate rad/s, height m], ...], '
                             'each held until the next; replaces the --axis ladder; permits --speed 0. A fifth element 1 '
                             'steers along the line through the first estimated pose (the spawn), like an operator watching '
                             'the robot: the yaw rate then comes from the estimated heading and lateral offset (GT with '
                             '--source ground_truth_state); 2 also holds the position where the entry began (vx from the '
                             'distance along the line, added to the entry\'s vx), as an operator does against a slope. '
                             'An entry may instead be an object {"time", "vx", "vy", "yaw_rate", "height"} (all but time optional: 0, or the nominal height), which adds vy')
    parser.add_argument("--mpc-rate", type=int, default=100)
    parser.add_argument("--launch-file", default="robot.launch.py")
    parser.add_argument("--robot-name", choices=["g1", "h2", "upkie", "pineapple", "pineapple_manipulator"], default="g1")
    parser.add_argument("--scene", help="Scene filename or absolute path; omitted generates an isolated flat test scene")
    parser.add_argument("--minimum-height", type=float, default=0.38)
    parser.add_argument("--startup-timeout", type=float, default=600.0)
    parser.add_argument("--model-error-onset", action="store_true", help="Switch the simulator's deferred model error "
                        "(model-error file with onset: request) on at the MPC takeover, so the start-up runs on the "
                        "nominal plant")
    parser.add_argument("--record-joints", action="store_true", help="Save latest joint sample with each base pose for collision analysis and render replay")
    parser.add_argument("--record-tracking", action="store_true", help="Enable 100 Hz controller tracking and record policy modes, planned wrenches and foot motion")
    parser.add_argument("--record-contact-forces", action="store_true",
                        help="At takeover spawn the YAML's contact_force_broadcaster and record its values every tick "
                             "(<prefix>_contact_forces.csv): the estimator's contact force IMM and the simulator's "
                             "contact-wrench sensors")
    parser.add_argument("--arm-target", type=json.loads, help="Optional JSON array for all shoulder/elbow positions, in robot.jointNames order")
    parser.add_argument("--arm-target-delay", type=float, default=2.0, help="Apply the arm target after MPC takeover [simulation s]")
    parser.add_argument("--launch-prefix", help="Optional debugger prefix for the MuJoCo process only")
    parser.add_argument("--wrench-sequence", type=Path, help="Optional MuJoCo wrench sequence YAML")
    parser.add_argument("--wrench-delay", type=float, default=8.0, help="First pulse after MPC takeover [simulation s]")
    parser.add_argument("--max-yaw-error", type=float, default=0.5, help="Maximum uncommanded heading change [rad]")
    parser.add_argument("--swing-duration", type=float, help="Override slow_walk single support [s] in the temporary YAML")
    parser.add_argument("--double-support", type=float, default=0.15)
    parser.add_argument("--source", choices=["ground_truth_state", "state_estimator"], default="ground_truth_state")
    parser.add_argument("--estimator", default="humanoid_inekf")
    parser.add_argument("--log-estimator", action="store_true",
                        help="With ground_truth_state, also run --estimator and record its odometry (it does not drive control)")
    parser.add_argument("--prefix", default="/tmp/wb_id_walk")
    parser.add_argument("--config", type=Path, help="Controller YAML (default: config/<robot-name>/ros2_controllers.yaml)")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=JSON", help="Override a dotted controller parameter in a temporary YAML")
    parser.add_argument("--set-estimator", action="append", default=[], metavar="KEY=JSON",
                        help="Override a dotted parameter of the --estimator controller in the temporary YAML")
    parser.add_argument("--launch-arg", action="append", default=[], metavar="NAME:=VALUE",
                        help="Extra robot.launch.py argument, e.g. initial_pose_file:=/abs/my_pose.yaml")
    args = parser.parse_args()
    if args.scene is None:
        args.scene = str(write_scene(Path(args.prefix + "_scene.xml"), args.robot_name))
    sequence = WrenchSequence.load(args.wrench_sequence) if args.wrench_sequence else None
    if args.wrench_delay < 0 or not math.isfinite(args.wrench_delay):
        parser.error("wrench delay must be finite and nonnegative")
    total_duration = args.settle + 2 * args.ramp + args.hold + args.rest
    if sequence and args.wrench_delay + sequence.duration > total_duration:
        parser.error("wrench sequence and recovery pause must fit inside the walking test")
    args.config = args.config or Path(__file__).resolve().parents[1] / "config" / args.robot_name / "ros2_controllers.yaml"
    height_override = args.height
    if args.hold <= 0 or args.ramp < 0 or (args.speed == 0 and not args.height_sequence and not args.gait_sequence
                                           and not args.command_sequence):
        parser.error("hold must be positive, ramp nonnegative, and speed nonzero")
    config = yaml.safe_load(args.config.read_text())
    params = config[CONTROLLER]["ros__parameters"]
    arm_names = [name for name in params["robot"]["jointNames"] if "shoulder" in name or "elbow" in name]
    if args.arm_target is not None:
        if (not isinstance(args.arm_target, list) or len(args.arm_target) != len(arm_names)
                or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in args.arm_target)):
            parser.error("arm-target must contain one finite position for each shoulder/elbow joint")
        if not math.isfinite(args.arm_target_delay) or args.arm_target_delay < 0:
            parser.error("arm-target-delay must be finite and nonnegative")
    if args.record_tracking:
        params["diagnostics"]["trackingRate"] = 100.0
    broadcaster = "contact_force_broadcaster"
    if args.record_contact_forces:
        declared = config.get("controller_manager", {}).get("ros__parameters", {}).get(broadcaster, {})
        if broadcaster not in config or "type" not in declared:
            parser.error(f"record-contact-forces needs {broadcaster} declared under controller_manager and its "
                         "parameters in the controller YAML")
        if args.source != "state_estimator" and not args.log_estimator:
            parser.error("record-contact-forces needs the estimator running (--source state_estimator or --log-estimator)")
    # Automated locomotion trials explicitly opt into standing up; interactive Upkie/Pineapple wait for the operator.
    if args.robot_name in ("upkie", "pineapple", "pineapple_manipulator"):
        params["bringUp"]["autoStart"] = True
    # A key absent from the robot YAML is accepted when the controller declares it (its parameter schema).
    schema = yaml.safe_load((Path(__file__).resolve().parents[1] / "src/controller/parameters.yaml").read_text())
    override(params, schema["humanoid_whole_body_inverse_dynamics_mpc_controller"], args.set, parser)
    if args.set_estimator:
        if args.estimator not in config:
            parser.error(f"set-estimator: no {args.estimator} block in the controller YAML")
        estimator_schema = Path(get_package_share_directory("legged_robot_state_estimator")) / "config" / \
            f"{args.estimator}_parameter.yaml"
        override(config[args.estimator]["ros__parameters"],
                 yaml.safe_load(estimator_schema.read_text())[args.estimator], args.set_estimator, parser)
    args.height = float(params["ocs2"]["reference"]["defaultBaseHeight"]) if args.height is None else args.height
    previous_time = -1.0
    for point in args.height_sequence:
        if (not isinstance(point, list) or len(point) != 2 or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in point) or
                not 0 <= point[0] < total_duration or point[0] <= previous_time or point[1] <= 0):
            parser.error("height-sequence needs increasing nonnegative times within the run and positive finite heights")
        previous_time = point[0]
    previous_time = -1.0
    for point in args.gait_sequence:
        if (not isinstance(point, list) or len(point) != 2 or not isinstance(point[0], (int, float)) or
                not isinstance(point[1], str) or not 0 <= point[0] < total_duration or point[0] <= previous_time):
            parser.error('gait-sequence needs increasing nonnegative times within the run and template names: [[t, "name"], ...]')
        previous_time = point[0]
    previous_time = -1.0
    limits = params["ocs2"]["reference"]
    for index, point in enumerate(args.command_sequence):
        if isinstance(point, dict):  # {"time", "vx", "vy", "yaw_rate", "height"} -> [time, vx, yaw rate, height, 0, vy]
            if not set(point) <= {"time", "vx", "vy", "yaw_rate", "height"} or "time" not in point or \
                    abs(point.get("vy", 0.0)) > limits["maxDisplacementVelocityY"]:
                parser.error("command-sequence objects need a time and only vx, vy, yaw_rate and height, vy within "
                             "the configured command limit")
            point = args.command_sequence[index] = [point["time"], point.get("vx", 0.0), point.get("yaw_rate", 0.0),
                                                   point.get("height", args.height), 0, point.get("vy", 0.0)]
        if (not isinstance(point, list) or len(point) not in (4, 5, 6) or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in point) or
                not 0 <= point[0] < total_duration or point[0] <= previous_time or point[3] <= 0 or
                abs(point[1]) > limits["maxDisplacementVelocityX"] or abs(point[2]) > limits["maxRotationVelocity"]):
            parser.error("command-sequence needs increasing nonnegative times within the run, vx and yaw rate within "
                         "the configured command limits and positive heights")
        previous_time = point[0]
    if args.swing_duration is not None:
        if args.swing_duration <= 0 or args.double_support <= 0:
            parser.error("swing duration and double support must be positive")
        swing, double_support = args.swing_duration, args.double_support
        params["ocs2"]["gait"]["templates"]["slow_walk"]["switchingTimes"] = [
            0.0, swing, swing + double_support, 2 * swing + double_support, 2 * (swing + double_support)]
    prefix = Path(args.prefix).resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    config_path = Path(str(prefix) + ".yaml")
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    scale = limits[{"vx": "maxDisplacementVelocityX", "vy": "maxDisplacementVelocityY", "yaw": "maxRotationVelocity"}[args.axis]]
    if abs(args.speed) > scale:
        parser.error("speed exceeds the configured command limit")
    normalized_speed = args.speed / scale
    launch_cmd = [
        "ros2", "launch",
    ]
    if args.launch_prefix:
        launch_cmd += ["--launch-prefix", args.launch_prefix, "--launch-prefix-filter", "mujoco_ros2_control$"]
    launch_cmd += [
        "legged_robot_mpc_controller", args.launch_file,
        f"robot_name:={args.robot_name}",
        f"mpc_controller_name:={CONTROLLER}", f"mujoco_model_file:={args.scene}",
        "rviz:=false", "mujoco_headless:=true", "base_command_device:=none",
        f"floating_base_source:={args.source}",
        f"floating_base_estimator:={args.estimator if args.source == 'state_estimator' or args.log_estimator else 'none'}",
        f"mpc_freq:={args.mpc_rate}", "mrt_freq:=1000",
        f"controllers_file:={config_path}",
    ]
    if height_override is not None:
        launch_cmd.append(f"ref_base_height:={args.height}")
    launch_cmd += args.launch_arg
    verdict = "TIMEOUT"
    result = vars(args).copy()
    result["config"] = str(args.config)
    result["wrench_sequence"] = str(args.wrench_sequence) if args.wrench_sequence else None
    if sequence:
        result["wrench_events"] = sequence.events
    process = None
    probe = None
    sender = None
    recorder = None
    spawner = None
    rclpy.init()
    log_path = Path(str(prefix) + ".log")
    package_prefix = Path(get_package_prefix("legged_robot_mpc_controller"))
    install = next((p for p in (package_prefix, *package_prefix.parents) if p.name == "install"), None)
    launch_cwd = install.parent if install is not None else Path.cwd()
    try:
        with log_path.open("w") as log, Path(str(prefix) + ".csv").open("w") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(["phase", "time", "x", "y", "z", "roll", "pitch", "yaw", "vx_body", "vy_body", "vz_body", "wz_body"])
            line_hold = any(len(point) == 5 and point[4] for point in args.command_sequence)
            probe = Probe(writer, args.record_joints, args.record_tracking, record_estimate=line_hold)
            line_origin = None
            hold_entry, hold_pose = None, None
            frame_yaw = float(params.get("target", {}).get("commandFrameYaw", 0.0))
            arm_publisher = probe.create_publisher(MpcTargets, "/humanoid/mpc_targets", QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)) if args.arm_target is not None else None
            arm_sent = False
            gait_publisher = probe.create_publisher(String, "/humanoid/gait_command", QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE)) if args.gait_sequence else None
            gait_sent = None
            sender = WrenchPublisher(probe, sequence) if sequence else None
            onset_client = probe.create_client(Trigger, "/mujoco_ros2_control/apply_model_error") \
                if args.model_error_onset else None
            onset_future = None
            process = subprocess.Popen(launch_cmd, cwd=launch_cwd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + args.startup_timeout
            start = None
            movement_start = None
            last_phase = None
            bad_since = None
            next_report = 0
            commanded_heights = []
            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.02)
                if process.poll() is not None:
                    verdict = "LAUNCH_EXITED"
                    break
                if start is None:
                    startup_log = log_path.read_text(errors="replace")
                    # The bring-up latched a fall before the MPC took over (a stand-up): it logs the tilt fault, then
                    # "-> fallen", so either line is a fall, checked before the generic fault markers.
                    if "-> fallen" in startup_log or "bring-up FAULT: trunk tilt" in startup_log:
                        verdict = "FALL"
                        result["fell_before_takeover"] = True
                        break
                    if "bring-up FAULT: stand-up handover rejected" in startup_log:  # the stand-up did not reach support
                        verdict = "STANDUP_FAULT"
                        break
                    if any(marker in startup_log for marker in ("while initializing controller", "Failed to configure",
                           "bring-up FAULT", "Failed to parse global arguments", "Caught exception in launch", "init failed:")):
                        verdict = "STARTUP_ERROR"
                        break
                if probe.gt is None:
                    continue
                if time.monotonic() - probe.last_wall > 10:
                    verdict = "STALE_ODOM"
                    break
                operator_pose = line_hold_pose(probe, args.source)
                if line_hold and line_origin is None and operator_pose is not None:
                    line_origin = operator_pose  # the spawn: the first pose the estimator reports, before the stand-up
                if start is None:
                    startup_log = log_path.read_text(errors="replace")
                    ready = "-> locomotion" in startup_log
                    if args.source == "ground_truth_state":
                        ready = ready or ("activated (ground-truth base)" in startup_log and
                                          "first MPC advance:" in startup_log)
                    if not ready:
                        probe.command(0.0, 0.0, args.height)
                        continue
                    start = probe.gt[0]
                    result["takeover_time"] = start
                    if args.record_contact_forces:
                        # A recorder process of its own (the broadcaster publishes every controller tick), then the
                        # broadcaster; the estimator's exported interfaces exist once it is active, by takeover.
                        names_path = Path(str(prefix) + "_contact_forces_names.json")
                        names_path.write_text(json.dumps(config[broadcaster]["ros__parameters"]["interfaces"]))
                        param_path = Path(str(prefix) + f"_{broadcaster}.yaml")
                        param_path.write_text(yaml.safe_dump({broadcaster: config[broadcaster]}, sort_keys=False))
                        recorder = subprocess.Popen(
                            [sys.executable, str(Path(__file__).resolve().parent / "record_float64_values.py"),
                             "--topic", f"/{broadcaster}/values", "--names-file", str(names_path),
                             "--output", str(prefix) + "_contact_forces.csv"],
                            stdout=open(str(prefix) + "_recorder.log", "w"), stderr=subprocess.STDOUT)
                        spawner = subprocess.Popen(
                            ["ros2", "run", "controller_manager", "spawner", broadcaster, "-c", "/controller_manager",
                             "-p", str(param_path)], cwd=launch_cwd,
                            stdout=open(str(prefix) + "_spawner.log", "w"), stderr=subprocess.STDOUT)
                    if onset_client is not None:
                        onset_future = onset_client.call_async(Trigger.Request())
                        result["model_error_onset_time"] = start
                    deadline = time.monotonic() + 6 * (args.settle + 2 * args.ramp + args.hold + args.rest) + 60
                elapsed = probe.gt[0] - start
                if onset_future is not None and onset_future.done():
                    response = onset_future.result()
                    onset_future = None
                    result["model_error_onset"] = response.message
                    if not response.success:
                        verdict = "STARTUP_ERROR"
                        break
                if arm_publisher is not None and not arm_sent and elapsed >= args.arm_target_delay:
                    target = MpcTargets()
                    target.command_type = "joint"
                    target.joint_names = arm_names
                    trajectory = MpcTargetTrajectories()
                    trajectory.time_trajectory = [0.0]
                    trajectory.state_trajectory = [MpcState(value=args.arm_target)]
                    trajectory.input_trajectory = [MpcInput(value=[])]
                    target.target_trajectories = [trajectory]
                    arm_publisher.publish(target)
                    arm_sent = True
                    print("ARM_TARGET sent", flush=True)
                if sender:
                    sender.send(elapsed - args.wrench_delay)
                if elapsed < args.settle:
                    phase, fraction = "settle", 0.0
                elif elapsed < args.settle + args.ramp:
                    phase, fraction = "ramp_in", (elapsed - args.settle) / args.ramp
                elif elapsed < args.settle + args.ramp + args.hold:
                    phase, fraction = "walk", 1.0
                elif elapsed < args.settle + 2 * args.ramp + args.hold:
                    phase, fraction = "ramp_out", 1 - (elapsed - args.settle - args.ramp - args.hold) / args.ramp
                else:
                    phase, fraction = "rest", 0.0
                probe.phase = phase
                if phase != last_phase:
                    print(f"PHASE {phase} t={elapsed:.2f}", flush=True)
                    last_phase = phase
                    if phase in ("ramp_in", "walk") and movement_start is None:
                        movement_start = probe.gt
                command = normalized_speed * fraction
                height_command = args.height
                for height_time, height_value in args.height_sequence:
                    if elapsed >= height_time:
                        height_command = height_value
                commanded_heights.append((elapsed, height_command, probe.gt[3]))
                if gait_publisher is not None:
                    gait = next((name for when, name in reversed(args.gait_sequence) if elapsed >= when), None)
                    if gait is not None and gait != gait_sent:
                        gait_publisher.publish(String(data=gait))
                        gait_sent = gait
                        print(f"GAIT {gait or '(ladder)'} t={elapsed:.2f}", flush=True)
                joystick = next((point for point in reversed(args.command_sequence) if elapsed >= point[0]), None)
                if joystick is not None:
                    yaw_rate, vx = joystick[2], joystick[1]
                    if len(joystick) == 5 and joystick[4] and line_origin is not None and operator_pose is not None:
                        yaw_rate = line_hold_yaw_rate(operator_pose, line_origin, frame_yaw, limits["maxRotationVelocity"])
                        if joystick[4] == 2:
                            if hold_entry is not joystick:
                                hold_entry, hold_pose = joystick, operator_pose
                            vx += position_hold_speed(operator_pose, hold_pose, line_origin, frame_yaw)
                    vy = joystick[5] / limits["maxDisplacementVelocityY"] if len(joystick) == 6 and joystick[5] else 0.0
                    probe.command(vx / limits["maxDisplacementVelocityX"], vy, joystick[3],
                                  yaw_rate / limits["maxRotationVelocity"])
                elif args.command_sequence:
                    probe.command(0.0, 0.0, height_command)
                else:
                    probe.command(command if args.axis == "vx" else 0.0, command if args.axis == "vy" else 0.0,
                                  height_command, command if args.axis == "yaw" else 0.0)
                _, x, y, z, roll, pitch, yaw, *_ = probe.gt
                if elapsed >= next_report:
                    print(f"t={elapsed:.1f} xyz=({x:.3f},{y:.3f},{z:.3f}) rpy=({roll:.3f},{pitch:.3f},{yaw:.3f})", flush=True)
                    next_report = elapsed + 5
                bad = z < args.minimum_height or abs(roll) > 0.8 or abs(pitch) > 0.8
                bad_since = (bad_since if bad_since is not None else elapsed) if bad else None
                if bad_since is not None and elapsed - bad_since > 0.15:
                    verdict = "FALL"
                    break
                if elapsed >= args.settle + 2 * args.ramp + args.hold + args.rest:
                    dx, dy = x - movement_start[1], y - movement_start[2]
                    # Forward and lateral are the command frame's axes (target.commandFrameYaw about the base z).
                    yaw0 = movement_start[6]
                    heading0 = yaw0 + float(params.get("target", {}).get("commandFrameYaw", 0.0))
                    displacement = dx * math.cos(heading0) + dy * math.sin(heading0) if args.axis == "vx" else -dx * math.sin(heading0) + dy * math.cos(heading0)
                    expected = args.speed * (args.hold + args.ramp)
                    cross_axis = -dx * math.sin(heading0) + dy * math.cos(heading0) if args.axis == "vx" else dx * math.cos(heading0) + dy * math.sin(heading0)
                    yaw_error = max(abs(math.remainder(s[6] - yaw0, 2 * math.pi)) for s in probe.samples)
                    result.update(displacement=displacement, expected_displacement=expected,
                                  cross_axis_displacement=cross_axis, max_observed_yaw_error=yaw_error)
                    verdict = "SUCCESS" if (expected == 0 or (displacement / expected > 0.5 and yaw_error <= args.max_yaw_error
                                             and abs(cross_axis) < 0.35 * abs(expected))) else "NO_TRACKING"
                    if args.axis == "yaw":
                        movement = [movement_start] + [s for s in probe.samples if s[0] > movement_start[0]]
                        rotation = sum(math.remainder(b[6] - a[6], 2 * math.pi) for a, b in zip(movement, movement[1:]))
                        drift = max(math.hypot(s[1] - movement_start[1], s[2] - movement_start[2]) for s in movement)
                        result.update(rotation=rotation, expected_rotation=expected, max_translation_drift=drift)
                        verdict = "SUCCESS" if 0.5 < rotation / expected < 1.5 and drift < 0.5 else "NO_TRACKING"
                    break
            if start is not None:
                result["sim_seconds"] = probe.gt[0] - start
            if args.height_sequence:
                result["height_tracking"] = []
                steps = [[0.0, args.height], *args.height_sequence]
                for index, (begin, requested) in enumerate(steps):
                    end = steps[index + 1][0] if index + 1 < len(steps) else total_duration
                    values = [z for t, _, z in commanded_heights if begin + 2.0 <= t < end]
                    if values:
                        result["height_tracking"].append(dict(begin=begin, requested=requested,
                            mean_measured=sum(values) / len(values),
                            mean_abs_error=sum(abs(z-requested) for z in values) / len(values),
                            max_abs_error=max(abs(z-requested) for z in values)))
                if verdict == "SUCCESS" and any(s["mean_abs_error"] > .015 for s in result["height_tracking"]):
                    verdict = "HEIGHT_TRACKING_ERROR"
                with Path(str(prefix) + "_height.csv").open("w") as file:
                    writer = csv.writer(file)
                    writer.writerow(("elapsed", "command_height", "measured_height"))
                    writer.writerows(commanded_heights)
            if probe.samples:
                result.update(min_z=min(s[3] for s in probe.samples),
                              max_roll=max(abs(s[4]) for s in probe.samples),
                              max_pitch=max(abs(s[5]) for s in probe.samples), final_state=probe.gt)
            if sequence and start is not None:
                verified = []
                for event in sequence.events:
                    begin = start + args.wrench_delay + event["start"]
                    end = start + args.wrench_delay + event["end"]
                    force_norm = math.sqrt(sum(x*x for x in event["force"]))
                    torque_norm = math.sqrt(sum(x*x for x in event["torque"]))
                    # Feedback is body-frame; magnitudes are invariant to rotation.
                    matches = [row for row in probe.wrenches if row[1] == event["link"]
                               and begin - 0.05 <= row[0] <= end + 0.1
                               and abs(math.sqrt(sum(x*x for x in row[2:5])) - force_norm) < 0.01
                               and abs(math.sqrt(sum(x*x for x in row[5:8])) - torque_norm) < 0.01]
                    verified.append(dict(link=event["link"], samples=len(matches),
                                         measured_span=matches[-1][0] - matches[0][0] if matches else 0.0))
                result["wrench_feedback"] = verified
                result["push_verified"] = all(
                    check["samples"] >= 2 and check["measured_span"] >= 0.7 * event["duration"]
                    for check, event in zip(verified, sequence.events))
                recovery = [s for s in probe.samples if s[0] > start + args.wrench_delay + sequence.duration - 1.0]
                if recovery:
                    result["push_final_recovery"] = dict(min_z=min(s[3] for s in recovery),
                                                         max_roll=max(abs(s[4]) for s in recovery),
                                                         max_pitch=max(abs(s[5]) for s in recovery))
                if not result["push_verified"] and verdict == "SUCCESS":
                    verdict = "WRENCH_NOT_VERIFIED"
            if probe.walk_samples:
                count = len(probe.walk_samples)
                result.update(walk_mean_vx=sum(s[7] for s in probe.walk_samples) / count,
                              walk_mean_vy=sum(s[8] for s in probe.walk_samples) / count,
                              walk_mean_wz=sum(s[10] for s in probe.walk_samples) / count,
                              walk_mean_z=sum(s[3] for s in probe.walk_samples) / count)
                first, last = probe.walk_samples[0], probe.walk_samples[-1]
                duration = last[0] - first[0]
                if duration > 0:
                    result.update(walk_pose_mean_vx_world=(last[1] - first[1]) / duration,
                                  walk_pose_mean_vy_world=(last[2] - first[2]) / duration)
    finally:
        if probe is not None:
            # The odometry CSV is closed by now; later callbacks must not write to it.
            probe.writer = csv.writer(open(os.devnull, "w"))
        if sender is not None:
            for _ in range(5):
                sender.stop()
                rclpy.spin_once(probe, timeout_sec=0.01)
        if probe is not None and sequence:
            with Path(str(prefix) + "_wrenches.csv").open("w") as file:
                writer = csv.writer(file)
                writer.writerow(["time", "link", "fx_body", "fy_body", "fz_body", "mx_body", "my_body", "mz_body"])
                writer.writerows(probe.wrenches)
        if probe is not None and probe.replay:
            Path(str(prefix) + "_replay.json").write_text(json.dumps(probe.replay))
        if probe is not None and probe.tracking_rows:
            with Path(str(prefix) + "_tracking.csv").open("w") as file:
                writer = csv.writer(file)
                writer.writerow(["test_phase", *probe.tracking_names])
                writer.writerows(probe.tracking_rows)
        if probe is not None and probe.solver_rows:
            with Path(str(prefix) + "_solver.csv").open("w") as file:
                writer = csv.writer(file)
                writer.writerow(["test_phase", *probe.solver_names])
                writer.writerows(probe.solver_rows)
        if spawner is not None:
            try:
                result["contact_force_spawner_exit"] = spawner.wait(timeout=30)
            except subprocess.TimeoutExpired:
                spawner.kill()
                spawner.wait()
                result["contact_force_spawner_exit"] = "TIMEOUT"
        if recorder is not None:
            recorder.send_signal(signal.SIGINT)
            try:
                recorder.wait(timeout=15)
            except subprocess.TimeoutExpired:
                recorder.kill()
                recorder.wait()
            lines = Path(str(prefix) + "_recorder.log").read_text(errors="replace").strip().splitlines()
            result["contact_force_recorder"] = lines[-1] if lines else None
            result["contact_force_recorder_exit"] = recorder.returncode
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        if probe is not None:
            probe.destroy_node()
        rclpy.shutdown()
        result["verdict"] = verdict
        result["balance_survived"] = verdict in ("SUCCESS", "NO_TRACKING")
        Path(str(prefix) + ".json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2), flush=True)
    return 0 if verdict == "SUCCESS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
