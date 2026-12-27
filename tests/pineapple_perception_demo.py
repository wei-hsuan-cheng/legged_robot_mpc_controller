#!/usr/bin/env python3
"""Record a Pineapple perception trial and the estimated-state topics needed for stacked RViz/MuJoCo replay.

With --gait auto no gait is requested: the terrain gait supervisor chooses between wheel drive and trot. A named
gait is requested for the whole run with the supervisor off, for comparison.
"""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]


def stop(process):
    """Interrupt the whole process group: `ros2 run` does not pass signals on to the node it starts."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def gait_phases(log, start):
    """Captions from the controller log: the supervisor's [TerrainGait] decisions (which gait, and why) and, with the
    step planner, its [TerrainStep] steps (a tire stepping once per edge while the other rolls) and crowded edges."""
    lines = log.read_text(errors="replace").splitlines() if log.exists() else []
    planner = any("[TerrainStep]" in line for line in lines)
    gait = re.compile(r"\[TerrainGait\] t=([\d.]+) (\w+) \((\w+)\)"
                      r"(?:: jump ([\d.e-]+) m at [\d.e-]+ m on the (\w+))?")
    step = re.compile(r"\[TerrainStep\] t=[\d.]+ (left|right) lift-off ([\d.]+) at .*touchdown ([\d.]+) at "
                      r".*: edge ([\d.e-]+) m")
    crowd = re.compile(r"\[TerrainStep\] t=([\d.]+) (crowded edges|edges apart)")
    events = [[start, 0, "Perceptive WB-ID MPC: wheel drive"]]
    crowded = False
    for line in lines:
        if (match := crowd.search(line)):
            crowded = match.group(2) == "crowded edges"
            if crowded:
                events.append([float(match.group(1)), 1, "Trot: edges too close to roll between"])
            continue
        if (match := step.search(line)):
            foot, lift, touch, rise = match.groups()
            if float(rise) == 0.0:
                continue  # a stepping gait's swing kept in the schedule, not a planned step
            way = "up" if float(rise) > 0 else "down"
            text = f"Wheel drive, planned step: {foot} tire {100 * abs(float(rise)):.1f} cm {way}"
            events.append([float(lift), 2, text])
            events.append([float(touch), 1, "Wheel drive"])
            continue
        if not (match := gait.search(line)):
            continue
        t, name, reason, jump, track = match.groups()
        if planner and reason in ("edge", "dwell") and not crowded:
            continue  # the planner steps for the edge; the stance gait stays wheel drive
        if name == "wheel_drive":
            text = "Wheel drive: no step ahead"
        elif reason == "edge":
            text = f"Trot: {100 * float(jump):.1f} cm step ahead, {track} track"
        else:
            text = {"unknown": "Trot: unmapped ground ahead", "balance": "Trot: balance",
                    "misaligned": "Trot: map off proprioception (odometry slip)"}.get(reason, "Trot")
        events.append([float(t), 1, text])
    events.sort()
    phases = []
    for t, _, text in events:
        if phases and abs(t - phases[-1][0]) < 1e-6:
            phases[-1][1] = text
        elif not phases or phases[-1][1] != text:
            phases.append([t, text])
    return phases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True,
                        help="New evidence directory; existing bags are not overwritten")
    parser.add_argument("--duration", type=float, default=124.0, help="Commanded duration after takeover [s]")
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--stand", type=float, default=1.0, help="Standing still after the commanded duration [s]")
    parser.add_argument("--gait", default="auto", help="auto (terrain gait supervisor), trot or wheel_drive")
    parser.add_argument("--scene", default="scene_gauntlet.xml", help="'flat': the harness's isolated flat scene")
    parser.add_argument("--wrench-sequence", type=Path, help="MuJoCo wrench sequence YAML (push tests)")
    parser.add_argument("--wrench-delay", type=float, default=8.0)
    parser.add_argument("--set", action="append", default=[], metavar="KEY=JSON")
    parser.add_argument("--set-estimator", action="append", default=[], metavar="KEY=JSON",
                        help="Estimator parameter override, e.g. wheel.slipGate=0.15")
    parser.add_argument("--no-bag", action="store_true", help="Skip the replay bag (statistics only)")
    parser.add_argument("--no-lidar", action="store_true",
                        help="Bag without the lidar returns: no display filter node, no scan recording for the viewer")
    parser.add_argument("--no-probe", action="store_true",
                        help="Skip the map-rate probe too: its map decoding and the replay recorders load the CPU "
                             "the MPC shares (p95 MPC update gap 11 ms instead of 6 ms in the gauntlet)")
    parser.add_argument("--blind", action="store_true",
                        help="Proprioceptive baseline: terrain_perception:=false, no map or bag (needs --gait)")
    parser.add_argument("--lidar-odometry", choices=("auto", "on", "off"), default="auto",
                        help="The estimator fuses the Mid-360 scans (launch lidar_odometry); auto: with perception")
    args = parser.parse_args()
    directory = args.output.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    bag = directory / "bag"
    if bag.exists() or (directory / "run.json").exists():
        parser.error("Use a new output directory to preserve earlier evidence")
    if args.duration < 3 or not 0 < args.speed <= 1:
        parser.error("duration must be >= 3 s and speed within (0, 1] m/s")
    if args.blind and args.gait == "auto":
        parser.error("--blind has no gait supervisor; choose --gait trot or wheel_drive")
    args.no_bag = args.no_bag or args.blind
    processes, streams = [], []
    try:
        if not args.no_bag:
            stream = (directory / "bag.log").open("w")
            streams.append(stream)
            processes.append(subprocess.Popen([
                "ros2", "bag", "record", "-s", "mcap", "--use-sim-time", "-o", str(bag), "-e",
                r"/performance_visualization/.*|/tf|/tf_static|/robot_description|/clock|"
                r"/terrain/elevation_map/visualization|/terrain/plane_segmentation/boundaries"
                + ("" if args.no_lidar else "|/terrain/lidar/display"),
            ], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True))
            if not args.no_lidar:
                stream = (directory / "lidar_display.log").open("w")
                streams.append(stream)
                processes.append(subprocess.Popen([
                    "ros2", "run", "legged_robot_mpc_controller", "lidar_display.py", "--ros-args",
                    "--params-file", str(ROOT / "config/pineapple/terrain_perception.yaml"), "-p", "use_sim_time:=true",
                ], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True))
            time.sleep(2)
        end = args.duration
        command = [sys.executable, str(ROOT / "tests/wb_id_walk_test.py"),
                   "--robot-name", "pineapple", "--source", "state_estimator", "--estimator", "humanoid_linear_kf",
                   "--mpc-rate", "200", "--minimum-height", "0.14", "--settle", "1", "--ramp", "0",
                   "--hold", str(end + args.stand), "--rest", "2",
                   "--command-sequence", json.dumps([[1, args.speed, 0, 0.36, 1], [end, 0, 0, 0.36]]),
                   "--launch-arg", f"terrain_perception:={str(not args.blind).lower()}",
                   "--record-joints", "--record-tracking", "--prefix", str(directory / "run")]
        if not (args.blind or args.no_probe):
            command += ["--record-terrain"]
        if args.lidar_odometry != "auto":
            command += ["--launch-arg", f"lidar_odometry:={str(args.lidar_odometry == 'on').lower()}"]
        if args.scene != "flat":
            command += ["--scene", args.scene]
        if not (args.no_bag or args.no_lidar):
            command += ["--record-lidar"]
        if args.gait != "auto":
            command += ["--gait-sequence", json.dumps([[1, args.gait], [end, ""]]),
                        "--set", "ocs2.gait.autoSwitch.activate=false"]
        if args.wrench_sequence:
            command += ["--wrench-sequence", str(args.wrench_sequence.resolve()),
                        "--wrench-delay", str(args.wrench_delay)]
        for item in args.set:
            command += ["--set", item]
        for item in args.set_estimator:
            command += ["--set-estimator", item]
        stream = (directory / "run.out").open("w")
        streams.append(stream)
        status = subprocess.call(command, stdout=stream, stderr=subprocess.STDOUT)
    finally:
        for process in reversed(processes):
            stop(process)
        for stream in streams:
            stream.close()
    result = json.loads((directory / "run.json").read_text())
    courses = {"scene_gauntlet.xml": ("pineapple_gauntlet.xml", "Pineapple gauntlet"),
               "scene_stairs.xml": ("pineapple_stairs.xml", "Pineapple steps and stairs"),
               "scene_staircase.xml": ("pineapple_staircase.xml", "Pineapple 12.5 cm staircase")}
    if result.get("takeover_time") is not None and args.scene in courses:
        start = result["takeover_time"]
        terrain, caption = courses[args.scene]
        labels = {"start": start - 1.0, "end": start + result["sim_seconds"],
                  "terrain_mjcf": os.path.relpath(ROOT / "description/mujoco/terrains" / terrain, directory),
                  "scene_caption": caption + ", Mid-360 + wheel-aware KF, gait: " + args.gait,
                  "phases": [[start - 1, "Stand-up"]] + gait_phases(directory / "run.log", start)}
        (directory / "run_labels.json").write_text(json.dumps(labels, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return status


if __name__ == "__main__":
    sys.exit(main())
