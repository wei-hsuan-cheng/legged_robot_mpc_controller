#!/usr/bin/env python3
"""Score a Pineapple jump from GT replay, measured contact forces and motor diagnostics.

Tire heights are taken above each tire's own pre-jump height, so a jump on a ramp or with one tire raised scores
like one on flat ground (tire_ground_m reports the two pre-jump heights, horizontal_drift_m how far the base moved).
`motion` reports a moving jump: the speed and yaw rate it carried (log) against the GT ones before, in flight and
after, and the heights it started from and returned to.

Run with the Python MuJoCo/numpy/matplotlib environment:
  python3 tests/tuning/analyze_pineapple_jump.py PREFIX [--plot]
GT is used for scoring only, never fed back into the estimated-state test.
"""

import argparse
import csv
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def analyze(prefix, plot=False):
    prefix = str(prefix)
    result = json.loads(Path(prefix + ".json").read_text())
    replay = json.loads(Path(prefix + "_replay.json").read_text())
    log = Path(prefix + ".log").read_text()
    starts = re.findall(r"\[Jump\] start=([\d.]+) takeoff=([\d.]+) touchdown=([\d.]+) end=([\d.]+)", log)
    windows = [tuple(map(float, item)) for item in starts]
    carried = [tuple(map(float, item)) for item in
               re.findall(r"\[Jump\] start=.* waited=([-\d.e]+) speed=([-\d.e]+) yaw rate=([-\d.e]+)", log)]
    if not windows:
        begin = result["takeover_time"] + result["gait_sequence"][0][0]
        windows = [(begin, begin, begin + 0.75, begin + 3.0)]
    model = mujoco.MjModel.from_xml_path(str(ROOT / "description/mujoco/robots/pineapple/pineapple.xml"))
    data = mujoco.MjData(model)
    times = np.array([s["time"] for s in replay])
    positions = np.array([s["position"] for s in replay])
    base = positions[:, 2]
    quaternions = np.array([s["quaternion_wxyz"] for s in replay])
    gt_tilt = np.arccos(np.clip(1-2*(quaternions[:, 1]**2+quaternions[:, 2]**2), -1, 1))
    # GT heading, yaw rate and horizontal speed in the heading frame (central differences, 0.01 s replay).
    w, qx, qy, qz = quaternions.T
    yaw = np.unwrap(np.arctan2(2*(w*qz + qx*qy), 1 - 2*(qy**2 + qz**2)))
    yaw_rate = np.gradient(yaw, times)
    vx, vy = np.gradient(positions[:, 0], times), np.gradient(positions[:, 1], times)
    forward_speed = np.cos(yaw)*vx + np.sin(yaw)*vy
    lateral_speed = -np.sin(yaw)*vx + np.cos(yaw)*vy
    wheel_heights, com_heights = [], []
    for s in replay:
        data.qpos[:3] = s["position"]
        data.qpos[3:7] = s["quaternion_wxyz"]
        for name, q in zip(s["names"], s["q"]):
            data.qpos[model.joint(name).qposadr[0]] = q
        mujoco.mj_forward(model, data)
        wheel_heights.append([data.geom_xpos[model.geom(side + "_tire_collision").id, 2] - 0.0925
                              for side in ("left", "right")])
        com_heights.append(data.subtree_com[1, 2])
    wheel_heights, com_heights = np.array(wheel_heights), np.array(com_heights)
    with open(prefix + "_tracking.csv") as f:
        rows = list(csv.DictReader(f))
    col = lambda k: np.array([float(r.get(k, "nan") or "nan") for r in rows])
    ts = col("t")
    forces = np.array([col(f"meas_contact/{s}_wheel_contact/normal_force") for s in ("left", "right")]).T
    urdf = ET.parse(ROOT / "description/urdf/robots/pineapple/pineapple.urdf")
    limits = {j.get("name"): {k: float(j.find("limit").get(k)) for k in ("effort", "velocity")}
              for j in urdf.findall("joint") if j.get("type") != "fixed"}
    with open(prefix + "_solver.csv") as f:
        solver = list(csv.DictReader(f))
    scores = []
    for index, (start, takeoff, touchdown, end) in enumerate(windows):
        sel = (times >= start) & (times <= end + 2)
        before = (times >= start - 0.25) & (times < start)
        if not np.any(sel) or not np.any(before):
            continue
        z0 = float(np.median(base[before]))
        com0 = float(np.median(com_heights[before]))
        ground = np.median(wheel_heights[before], axis=0)  # each tire's ground (0 on flat ground)
        clear = wheel_heights - ground
        lift = np.max(np.min(clear[sel], axis=1))
        sensor = (ts >= start) & (ts <= end + 2)
        airborne = sensor & np.all(forces < 0.5, axis=1)
        bouts = np.split(np.flatnonzero(airborne), np.where(np.diff(np.flatnonzero(airborne)) > 1)[0] + 1)
        max_flight = max((ts[b[-1]] - ts[b[0]] for b in bouts if b.size), default=0)
        motors = {}
        for j, bounds in limits.items():
            motors[j] = {"measured_peak_Nm": float(np.nanmax(np.abs(col("meas_tau/" + j)[sensor]))),
                         "planned_peak_Nm": float(np.nanmax(np.abs(col("plan_tau/" + j)[sensor]))),
                         "measured_peak_rad_s": float(np.nanmax(np.abs(col("meas_v/" + j)[sensor]))),
                         "effort_limit_Nm": bounds["effort"], "velocity_limit_rad_s": bounds["velocity"]}
        late = (ts >= end) & (ts <= end + 1.5)
        tilt = max(float(np.nanmax(np.abs(col("obs_base/" + a)[sensor]))) for a in ("pitch", "roll"))
        rise = float(np.max(base[sel]) - z0)
        settled = bool(np.any(late) and max(np.nanmax(np.abs(col("obs_base/" + a)[late]))
                                          for a in ("pitch", "roll")) < 0.15)
        height_pass = bool(rise >= 0.30 and lift >= 0.30 and max_flight > 0.1 and settled and
                           result.get("balance_survived", False))
        effort_pass = all(m["measured_peak_Nm"] <= 1.001*m["effort_limit_Nm"] for m in motors.values())
        plan_pass = all(m["planned_peak_Nm"] <= 1.01*m["effort_limit_Nm"] for m in motors.values())
        speed_pass = all(m["measured_peak_rad_s"] <= 1.01*m["velocity_limit_rad_s"] for m in motors.values())
        # Phase: when the base and the tires (the lower one) peak, how far the base had risen when both tires left
        # the ground, and how far the landing compressed below the pre-jump height.
        lowest = np.min(clear, axis=1)
        flight = sel & (times <= touchdown + 0.3)
        base_apex = float(times[flight][np.argmax(base[flight])])
        wheel_apex = float(times[flight][np.argmax(lowest[flight])])
        off = np.flatnonzero(sel & (lowest > 0.005))
        liftoff = float(times[off[0]]) if off.size else float("nan")
        landing = (times >= touchdown) & (times <= end)
        ratio = lambda key, limit: max(m[key] / m[limit] for m in motors.values())
        power = {j: float(np.nanmax(np.abs(col("meas_tau/" + j)[sensor] * col("meas_v/" + j)[sensor]))) for j in limits}
        phase = dict(base_apex_s=base_apex - takeoff, wheel_apex_s=wheel_apex - takeoff,
                     wheel_lag_s=wheel_apex - base_apex, liftoff_s=liftoff - takeoff,
                     base_rise_at_liftoff_m=float(np.interp(liftoff, times, base) - z0) if off.size else float("nan"),
                     landing_dip_m=float(z0 - np.min(base[landing])) if np.any(landing) else float("nan"),
                     peak_speed_ratio=ratio("measured_peak_rad_s", "velocity_limit_rad_s"),
                     peak_planned_torque_ratio=ratio("planned_peak_Nm", "effort_limit_Nm"),
                     peak_applied_torque_ratio=ratio("measured_peak_Nm", "effort_limit_Nm"),
                     peak_power_W=max(power.values()))
        # Foot-clearance jump (ocs2.reference.jump.footClearance): high tires, a low base, tires peaking after the
        # base, a landing that compresses below the standing height, within torque and near the speed limits.
        phase["foot_jump_checks"] = {
            "clearance_ge_0.28": bool(lift >= 0.28), "base_rise_le_0.15": bool(rise <= 0.15),
            "wheel_lag_ge_0.03s": bool(phase["wheel_lag_s"] >= 0.03), "landing_dip_ge_0.06": bool(phase["landing_dip_m"] >= 0.06),
            "stable": bool(settled and result.get("balance_survived", False)),
            "torque_within_limits": bool(effort_pass and plan_pass)}  # joint speed: reported (peak_speed_ratio), no bar
        phase["foot_jump_pass"] = all(phase["foot_jump_checks"].values())
        scores.append(dict(start=start, takeoff=takeoff, touchdown=touchdown, end=end, baseline_z_m=z0,
                           base_rise_m=rise, com_rise_m=float(np.max(com_heights[sel])-com0),
                           simultaneous_wheel_clearance_m=float(lift), longest_sampled_flight_s=float(max_flight),
                           tire_ground_m=ground.tolist(), horizontal_drift_m=float(np.max(np.linalg.norm(
                               positions[sel, :2] - np.median(positions[before, :2], axis=0), axis=1))),
                           max_estimated_tilt_rad=tilt, max_gt_tilt_rad=float(np.max(gt_tilt[sel])),
                           stable_after_recovery=settled, motors=motors, **phase,
                           height_and_landing_pass=height_pass, applied_effort_within_limits=effort_pass,
                           planned_effort_within_limits=plan_pass, speed_within_urdf_limits=speed_pass,
                           accepted=height_pass and effort_pass and plan_pass and speed_pass))
        # Moving jumps: the carried command (log), and the GT speed and yaw rate before, in flight and after.
        span = lambda a, b: (times >= a) & (times <= b)
        median = lambda values, a, b: float(np.median(values[span(a, b)])) if np.any(span(a, b)) else float("nan")
        motion = dict(waited_s=carried[index][0] if index < len(carried) else 0.0,
                      carried_speed_m_s=carried[index][1] if index < len(carried) else 0.0,
                      carried_yaw_rate_rad_s=carried[index][2] if index < len(carried) else 0.0,
                      speed_before_m_s=median(forward_speed, start - 0.3, start),
                      speed_flight_m_s=median(forward_speed, takeoff + 0.05, touchdown - 0.05),
                      speed_after_m_s=median(forward_speed, end, end + 0.5),
                      speed_range_m_s=[float(np.min(forward_speed[span(start, end)])),
                                       float(np.max(forward_speed[span(start, end)]))],
                      max_lateral_speed_m_s=float(np.max(np.abs(lateral_speed[span(start, end)]))),
                      yaw_rate_before_rad_s=median(yaw_rate, start - 0.3, start),
                      yaw_rate_flight_rad_s=median(yaw_rate, takeoff + 0.05, touchdown - 0.05),
                      yaw_rate_after_rad_s=median(yaw_rate, end, end + 0.5),
                      start_height_m=z0, end_height_m=median(base, end + 0.3, end + 0.8))
        scores[-1]["motion"] = motion
        for metric in ("advance_ms", "eq_sse", "eq_sse_near", "dyn_sse"):
            values = np.array([float(s[metric]) for s in solver if start <= float(s["t"]) <= end])
            scores[-1][metric] = {"max": float(np.max(values)), "p95": float(np.percentile(values, 95))}
    report = dict(prefix=prefix, verdict=result.get("verdict"), jumps=scores,
                  note="GT geometry replay is sampled/asynchronous; force and effort peaks are sampled at diagnostic rate.")
    Path(prefix + "_jump.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"verdict": report["verdict"], "jumps": [{k: v for k, v in s.items() if k != "motors"}
                                                             for s in scores]}, indent=2))
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(6, 1, figsize=(11, 14), sharex=True)
        origin = windows[0][0]
        ax[0].plot(times-origin, base, label="GT base")
        ax[0].plot(times-origin, com_heights, label="GT CoM")
        ax[0].plot(ts-origin, col("obs_base/z"), "--", label="estimated base")
        ax[0].plot(ts-origin, col("plan_base/z"), ":", label="optimized base")
        before = (times >= origin - 0.25) & (times < origin)
        ground = np.median(wheel_heights[before], axis=0)
        for i, side in enumerate(("left", "right")):
            ax[1].plot(times-origin, wheel_heights[:, i] - ground[i], label=side + " tire bottom above its pre-jump height (GT FK)")
            ax[2].plot(ts-origin, forces[:, i], label=side + " normal force")
        ax[1].plot(times-origin, base - np.median(base[before]), "k--", label="base rise above pre-jump height")
        for j, bounds in limits.items():
            ax[3].plot(ts-origin, col("meas_tau/"+j)/bounds["effort"], label=j)
            ax[4].plot(ts-origin, col("meas_v/"+j)/bounds["velocity"], label=j)
        ax[3].axhline(1, color="black", ls="--"); ax[3].axhline(-1, color="black", ls="--")
        ax[4].axhline(1, color="black", ls="--"); ax[4].axhline(-1, color="black", ls="--")
        for a in ("pitch", "roll"):
            ax[5].plot(ts-origin, col("obs_base/"+a), label=a)
        for axis, label in zip(ax, ("height [m]", "clearance [m]", "force [N]", "effort / limit", "speed / limit", "tilt [rad]")):
            axis.set_ylabel(label); axis.grid(alpha=0.3); axis.legend(loc="upper left", fontsize=7, ncol=2)
            axis.set_xlim(-0.4, windows[-1][3]-origin+2)
            for _, to, td, _ in windows:
                axis.axvspan(to-origin, td-origin, color="green", alpha=0.10)
        ax[-1].set_xlabel("time from first crouch start [s]; green = scheduled flight")
        ax[0].set_title(Path(prefix).name + ": measured jump, not configured height")
        fig.tight_layout(); fig.savefig(prefix + "_jump.png", dpi=140); plt.close(fig)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    analyze(args.prefix, args.plot)
