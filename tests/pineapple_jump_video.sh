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
    ros2 bag record -o "$D/bag" --use-sim-time \
      -e '/performance_visualization/.*|/tf|/tf_static|/robot_description|/clock' > "$D/bag.log" 2>&1 &
    BAG=$!
    # After the takeover: settle at the nominal height, jump at 3 s (released at 5 s), jump again at 7.5 s.
    python3 "$R/tests/wb_id_walk_test.py" --robot-name pineapple --mpc-rate 200 --source state_estimator \
      --estimator humanoid_linear_kf --minimum-height 0.15 --max-yaw-error 100 --record-joints --record-tracking \
      --axis vx --speed 0 --settle 0 --ramp 0 --hold 12 --rest 1 --command-sequence '[[0, 0, 0, 0.36]]' \
      --gait-sequence '[[3, "jump"], [5, ""], [7.5, "jump"], [9.5, ""]]' --prefix "$D/run" > "$D/run.out" 2>&1
    STATUS=$?
    sleep 2
    kill -TERM $BAG
    wait $BAG
    python3 - "$D" "$R" "$SLOW" <<'PY' || exit 1
import json, re, sys
from pathlib import Path
import yaml
d, root, slow = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3])
config = yaml.safe_load((root / "config/pineapple/ros2_controllers.yaml").read_text())
jump = config["humanoid_whole_body_inverse_dynamics_mpc_controller"]["ros__parameters"]["ocs2"]["reference"]["jump"]
feet = jump.get("footClearance", 0.0) > 0.0
result = json.loads((d / "run.json").read_text())
t0 = result.get("takeover_time")
if t0 is None:
    sys.exit(f"the run did not reach the MPC (see {d}/run.out)")
jumps = [tuple(map(float, m)) for m in re.findall(
    r"\[Jump\] start=([\d.]+) takeoff=([\d.]+) touchdown=([\d.]+) end=([\d.]+)", (d / "run.log").read_text())]
if not jumps:
    sys.exit("no [Jump] start line in run.log: the request was rejected or the jump is not configured")
phases = [[t0 - 1.5, "Planned stand-up"], [t0, "MPC: wheel balance"]]
subs = []
for k, (start, takeoff, touchdown, end) in enumerate(jumps, 1):
    phases += [[start, f"One-shot jump {k}"], [end, "MPC: wheel balance"]]
    subs += [[start, "crouch"], [takeoff - jump["thrustDuration"], "thrust"],
             [takeoff, "flight: the tires rise after the base" if feet else "flight (both wheels off, zero wrenches)"],
             [touchdown, "landing: compress below the standing height" if feet else "landing"],
             [touchdown + jump["landingDuration"], "recovery"], [end, ""]]
end = jumps[-1][3] + 1.0
labels = dict(terrain="none", start=t0 - 1.5, end=end, phases=phases, subtitles=sorted(subs))
(d / "run_labels.json").write_text(json.dumps(labels, indent=1) + "\n")
first = jumps[0]
(d / "slow_labels.json").write_text(json.dumps(dict(start=first[0] - 0.1, end=first[3] + 0.1)) + "\n")
# Fixed camera: the robot's mean position over the shown window, 0.45 m up, seen from -y.
samples = [s for s in json.loads((d / "run_replay.json").read_text()) if labels["start"] <= s["time"] <= end]
x = sum(s["position"][0] for s in samples) / len(samples)
y = sum(s["position"][1] for s in samples) / len(samples)
(d / "camera.json").write_text(json.dumps(dict(lookat=[x, y, 0.45])) + "\n")
rviz = (root / "config/rviz/pineapple_video.rviz").read_text()
for old, new in [("Target Frame: base_link", "Target Frame: <Fixed Frame>"), ("Distance: 2.0", "Distance: 2.6"),
                 ("Pitch: 0.2967059728390360", "Pitch: 0.10471975511965977"), ("Yaw: -0.6", "Yaw: -1.5707963267948966")]:
    assert rviz.count(old) == 1, old
    rviz = rviz.replace(old, new)
rviz = re.sub(r"Focal Point:\n( +)X: 0\n +Y: 0\n +Z: -0.15",
              lambda m: f"Focal Point:\n{m.group(1)}X: {x}\n{m.group(1)}Y: {y}\n{m.group(1)}Z: 0.45", rviz)
(d / "jump_camera.rviz").write_text(rviz)
print("verdict", result.get("verdict"), "jumps", len(jumps), "window", labels["start"], end, "lookat", x, y)
PY
    (Xvfb :99 -screen 0 1600x1000x24 > "$D/xvfb.log" 2>&1 &)
    sleep 2
    python3 "$R/tests/tuning/render_rviz_replay.py" "$D/bag" "$D/run_labels.json" "$D/rviz" \
      --rviz "$D/jump_camera.rviz" --joints "$D/run_replay.json" --display :99 || exit 1
    python3 "$R/tests/tuning/render_rviz_replay.py" "$D/bag" "$D/slow_labels.json" "$D/rviz_slow" --fps 120 \
      --rviz "$D/jump_camera.rviz" --joints "$D/run_replay.json" --display :99 || exit 1
    pkill -x Xvfb
    echo "recorded $D (run exit $STATUS); now: tests/pineapple_jump_video.sh render $NAME"
    exit $STATUS
    ;;
  render)
    PY=${PYTHON:-python3}
    TEXT=(); OUT=$NAME
    if [ "${3:-}" = --no-text ]; then TEXT=(--no-text); OUT=${NAME}_clean; fi
    LOOKAT=$("$PY" -c "import json; print(','.join(map(str, json.load(open('$D/camera.json'))['lookat'])))")
    read START END < <("$PY" -c "import json; d=json.load(open('$D/slow_labels.json')); print(d['start'], d['end'])")
    COMMON=(--robot pineapple --azimuth 90 --elev -6 --dist 2.6 "--lookat=$LOOKAT" "${TEXT[@]}")  # = : may start with -
    "$PY" "$R/tests/tuning/render_upkie_video.py" "$D/run" "${COMMON[@]}" --rviz-frames "$D/rviz" \
      --out "$D/realtime_$OUT.mp4" || exit 1
    "$PY" "$R/tests/tuning/render_upkie_video.py" "$D/run" "${COMMON[@]}" --rviz-frames "$D/rviz_slow" \
      --start "$START" --end "$END" --speed $SLOW --out "$D/slow_$OUT.mp4" || exit 1
    printf "file '%s'\nfile '%s'\n" "$D/realtime_$OUT.mp4" "$D/slow_$OUT.mp4" > "$D/concat_$OUT.txt"
    ffmpeg -y -loglevel error -f concat -safe 0 -i "$D/concat_$OUT.txt" -c copy "$D/$OUT.mp4"
    ls -la "$D/$OUT.mp4"
    ;;
  *)
    echo "usage: pineapple_jump_video.sh record [NAME] | render [NAME] [--no-text]"
    exit 2
    ;;
esac
