#!/bin/bash
# Pineapple one-shot jump video (docs/pineapple_jump.md): the planned stand-up, then two separate jump requests
# (/humanoid/gait_command "jump", held, released, requested again), RViz on top (estimated state, MPC optimized
# trajectory, future ghosts) and MuJoCo below. The camera is fixed in the world (side view, from -y), so the jump
# height shows against the floor; the end of the video replays the first jump at 0.25x.
#
#   record [NAME]  in the ros_jazzy container: runs the demo headless with the wheel KF in control, recording a bag,
#                  then steps RViz through it on a virtual display (Xvfb :99) for the real-time and slow-motion frames.
#   render [NAME] [--no-text]
#                  where MuJoCo 3.13, numpy, Pillow and ffmpeg are installed (PYTHON, default python3): NAME.mp4
#                  (real time, then the first jump at 0.25x, with captions and the base height); --no-text writes
#                  NAME_clean.mp4, the two views only.
#
# CASE=<tests/tuning/pineapple_suite.py terrain case> record [NAME] runs that case instead (jump_ramp: both tires on a
# 12-degree ramp; jump_split: one tire on a ramp, the other on the floor): its terrain, drive, hold and jump requests.
# Both views show the terrain (RViz: /terrain_markers); the real-time camera frames the whole drive, the slow motion
# the first jump.
#
# Everything goes to <repo>/demo_videos/NAME/ (git-ignored, default NAME pineapple_jump).
CMD=${1:?usage: pineapple_jump_video.sh record|render [NAME]}
NAME=${2:-pineapple_jump}
R=$(cd "$(dirname "$0")/.." && pwd)
D=$R/demo_videos/$NAME
mkdir -p "$D"
SLOW=0.25
case $CMD in
  record)
    source /root/ocs2_ros2_ws/install/setup.bash
    cd /root/ocs2_ros2_ws
    rm -rf "$D/bag" "$D/rviz" "$D/rviz_slow"
    TERRAIN=()
    if [ -n "${CASE:-}" ]; then
      # The suite case's commands, on its terrain (generated into $D/run_terrain.xml and $D/run_scene.xml).
      ARGS=$(python3 - "$R" "$CASE" "$D" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1] + "/tests/tuning")
import pineapple_suite as suite
case = suite.CASES[sys.argv[2]]
print("\n".join(case["args"] + ["--scene", str(suite.scene_for(case["terrain"], Path(sys.argv[3]), "run", "pineapple"))]))
PY
      ) || exit 1
      mapfile -t RUN <<< "$ARGS"
      TERRAIN=(--terrain-mjcf "$D/run_terrain.xml")
    else
      # After the takeover: settle at the nominal height, jump at 3 s (released at 5 s), jump again at 7.5 s.
      RUN=(--hold 12 --command-sequence '[[0, 0, 0, 0.36]]'
           --gait-sequence '[[3, "jump"], [5, ""], [7.5, "jump"], [9.5, ""]]')
    fi
    ros2 bag record -o "$D/bag" --use-sim-time \
      -e '/performance_visualization/.*|/tf|/tf_static|/robot_description|/clock' > "$D/bag.log" 2>&1 &
    BAG=$!
    python3 "$R/tests/wb_id_walk_test.py" --robot-name pineapple --mpc-rate 200 --source state_estimator \
      --estimator humanoid_linear_kf --minimum-height 0.15 --max-yaw-error 100 --record-joints --record-tracking \
      --axis vx --speed 0 --settle 0 --ramp 0 --rest 1 "${RUN[@]}" --prefix "$D/run" > "$D/run.out" 2>&1
    STATUS=$?
    sleep 2
    kill -TERM $BAG
    wait $BAG
    python3 - "$D" "$R" "$SLOW" "${CASE:-}" <<'PY' || exit 1
import json, math, re, sys
from pathlib import Path
import yaml
d, root, slow, case = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
config = yaml.safe_load((root / "config/pineapple/ros2_controllers.yaml").read_text())
jump = config["humanoid_whole_body_inverse_dynamics_mpc_controller"]["ros__parameters"]["ocs2"]["reference"]["jump"]
feet = jump.get("footClearance", 0.0) > 0.0
result = json.loads((d / "run.json").read_text())
t0 = result.get("takeover_time")
if t0 is None:
    sys.exit(f"the run did not reach the MPC (see {d}/run.out)")
log = (d / "run.log").read_text()
jumps = [tuple(map(float, m)) for m in re.findall(
    r"\[Jump\] start=([\d.]+) takeoff=([\d.]+) touchdown=([\d.]+) end=([\d.]+)", log)]
grounds = [abs(float(a) - float(b)) for a, b in re.findall(r"ground offsets L/R=([-\d.e+]+)/([-\d.e+]+)", log)]
if not jumps:
    sys.exit("no [Jump] start line in run.log: the request was rejected or the jump is not configured")
phases = [[t0 - 1.5, "Planned stand-up"], [t0, "MPC: wheel balance"]]
rest = "MPC: wheel balance"
labels = dict(terrain="none")
if case:
    sys.path.insert(0, str(root / "tests/tuning"))
    import pineapple_suite as suite
    args = suite.CASES[case]["args"]
    for entry in json.loads(args[args.index("--command-sequence") + 1]):
        hold = len(entry) == 5 and entry[4] == 2
        phases.append([t0 + entry[0], f"Drive along the line, {entry[1]:.1f} m/s" if entry[1] else
                       "Stop; the operator holds the spot" if hold else "Stop"])
        rest = "MPC: wheel balance, the operator holding the spot" if hold else rest
    labels.update(terrain_mjcf="run_terrain.xml", scene_caption={
        "jump_ramp": "both tires on a 12-degree ramp", "jump_split": "left tire on a ramp, right tire on the floor"}.get(case, case))
subs = []
for k, (start, takeoff, touchdown, end) in enumerate(jumps, 1):
    apart = f" (tire grounds {grounds[k - 1]:.2f} m apart)" if case and k <= len(grounds) and grounds[k - 1] > 0.01 else ""
    phases += [[start, f"One-shot jump {k}{apart}"], [end, rest]]
    subs += [[start, "crouch"], [takeoff - jump["thrustDuration"], "thrust"],
             [takeoff, "flight: the tires rise after the base" if feet else "flight (both wheels off, zero wrenches)"],
             [touchdown, "landing: compress below the standing height" if feet else "landing"],
             [touchdown + jump["landingDuration"], "recovery"], [end, ""]]
end = jumps[-1][3] + 1.0
labels.update(start=t0 - 1.5, end=end, phases=sorted(phases), subtitles=sorted(subs))
(d / "run_labels.json").write_text(json.dumps(labels, indent=1) + "\n")
first = jumps[0]
(d / "slow_labels.json").write_text(json.dumps(dict(start=first[0] - 0.1, end=first[3] + 0.1)) + "\n")
# Fixed cameras, seen from -y, 0.45 m above the ground: flat ground, the robot's mean position over the shown window
# for both; on terrain, the middle of the drive (far enough to frame it) in real time and the first jump in slow motion.
samples = [s for s in json.loads((d / "run_replay.json").read_text()) if labels["start"] <= s["time"] <= end]
x = sum(s["position"][0] for s in samples) / len(samples)
y = sum(s["position"][1] for s in samples) / len(samples)
camera = dict(lookat=[x, y, 0.45], dist=2.6)
if case:
    before = [s["position"] for s in samples if first[0] - 0.25 <= s["time"] < first[0]]
    jx, jy, jz = (sum(p[i] for p in before) / len(before) for i in range(3))
    ground = jz - config["humanoid_whole_body_inverse_dynamics_mpc_controller"]["ros__parameters"]["ocs2"]["reference"]["defaultBaseHeight"]
    xs = [s["position"][0] for s in samples]
    span = max(xs) - min(xs)
    # 1280x715 render area, 45-degree vertical field of view: the view is 1.79 * 2 tan(22.5 deg) * distance wide.
    camera = dict(lookat=[0.5 * (max(xs) + min(xs)), y, 0.45 + 0.5 * ground],
                  dist=max(2.6, (0.5 * span + 0.6) / (1.79 * math.tan(math.radians(22.5)))),
                  slow_lookat=[jx, jy, 0.45 + ground], slow_dist=2.6)
(d / "camera.json").write_text(json.dumps(camera) + "\n")
rviz = (root / "config/rviz/pineapple_video.rviz").read_text()
for old, new in [("Target Frame: base_link", "Target Frame: <Fixed Frame>"),
                 ("Pitch: 0.2967059728390360", "Pitch: 0.10471975511965977"), ("Yaw: -0.6", "Yaw: -1.5707963267948966")]:
    assert rviz.count(old) == 1, old
    rviz = rviz.replace(old, new)
for name, lookat, dist in [("jump_camera", camera["lookat"], camera["dist"]),
                           ("jump_camera_slow", camera.get("slow_lookat", camera["lookat"]), camera.get("slow_dist", camera["dist"]))]:
    view = rviz.replace("Distance: 2.0", f"Distance: {dist}")
    view = re.sub(r"Focal Point:\n( +)X: 0\n +Y: 0\n +Z: -0.15", lambda m: f"Focal Point:\n{m.group(1)}X: {lookat[0]}\n"
                  f"{m.group(1)}Y: {lookat[1]}\n{m.group(1)}Z: {lookat[2]}", view)
    (d / f"{name}.rviz").write_text(view)
print("verdict", result.get("verdict"), "jumps", len(jumps), "window", labels["start"], end, "camera", camera)
PY
    (Xvfb :99 -screen 0 1600x1000x24 > "$D/xvfb.log" 2>&1 &)
    sleep 2
    python3 "$R/tests/tuning/render_rviz_replay.py" "$D/bag" "$D/run_labels.json" "$D/rviz" \
      --rviz "$D/jump_camera.rviz" --joints "$D/run_replay.json" --display :99 "${TERRAIN[@]}" || exit 1
    python3 "$R/tests/tuning/render_rviz_replay.py" "$D/bag" "$D/slow_labels.json" "$D/rviz_slow" --fps 120 \
      --rviz "$D/jump_camera_slow.rviz" --joints "$D/run_replay.json" --display :99 "${TERRAIN[@]}" || exit 1
    pkill -x Xvfb
    echo "recorded $D (run exit $STATUS); now: tests/pineapple_jump_video.sh render $NAME"
    exit $STATUS
    ;;
  render)
    PY=${PYTHON:-python3}
    TEXT=(); OUT=$NAME
    if [ "${3:-}" = --no-text ]; then TEXT=(--no-text); OUT=${NAME}_clean; fi
    read LOOKAT DIST SLOW_LOOKAT SLOW_DIST < <("$PY" -c "import json; c = json.load(open('$D/camera.json'))
f = lambda v: ','.join(map(str, v))
print(f(c['lookat']), c.get('dist', 2.6), f(c.get('slow_lookat', c['lookat'])), c.get('slow_dist', c.get('dist', 2.6)))")
    read START END < <("$PY" -c "import json; d=json.load(open('$D/slow_labels.json')); print(d['start'], d['end'])")
    COMMON=(--robot pineapple --azimuth 90 --elev -6 "${TEXT[@]}")
    "$PY" "$R/tests/tuning/render_upkie_video.py" "$D/run" "${COMMON[@]}" --dist "$DIST" "--lookat=$LOOKAT" \
      --rviz-frames "$D/rviz" --out "$D/realtime_$OUT.mp4" || exit 1  # = : the focal point may start with -
    "$PY" "$R/tests/tuning/render_upkie_video.py" "$D/run" "${COMMON[@]}" --dist "$SLOW_DIST" "--lookat=$SLOW_LOOKAT" \
      --rviz-frames "$D/rviz_slow" --start "$START" --end "$END" --speed $SLOW --out "$D/slow_$OUT.mp4" || exit 1
    printf "file '%s'\nfile '%s'\n" "$D/realtime_$OUT.mp4" "$D/slow_$OUT.mp4" > "$D/concat_$OUT.txt"
    ffmpeg -y -loglevel error -f concat -safe 0 -i "$D/concat_$OUT.txt" -c copy "$D/$OUT.mp4"
    ls -la "$D/$OUT.mp4"
    ;;
  *)
    echo "usage: pineapple_jump_video.sh record [NAME] | render [NAME] [--no-text]"
    exit 2
    ;;
esac
