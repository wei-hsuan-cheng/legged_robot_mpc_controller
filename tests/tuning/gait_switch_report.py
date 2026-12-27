#!/usr/bin/env python3
"""Closed-loop report of a Pineapple perception run: gait decisions against the true terrain, tracking, swings.

Reads a pineapple_perception_demo.py directory (run.csv ground truth, run_tracking.csv plan and estimate, run.out with
the controller's [TerrainGait] lines, run.json) and the scene's terrain. The estimated (odom) tire positions are moved
to the world with the ground-truth and estimated base poses of their stamp.

Writes, in <run>/<out>: gait_report.png (terrain under both tracks with the stepping spans, speed, base attitude, tire
heights, swing clearance, all against the world x), edges.csv (each true height step on either track: the gait when
the tire got there and whether it rolled or stepped over it), swings.csv (lift-off, apex and touchdown of every
swing, its smallest clearance above the true terrain over the middle half of the swing, the distance of the touchdown
from the nearest true edge) and
summary.json.

  python gait_switch_report.py <run dir> [--terrain <terrain mjcf>] [--out gait_report] [--zoom T0 T1]

--zoom adds zoom_<T0>_<T1>.png: both tires' bottoms (estimate moved to the world) against the true ground under them,
planned and executed, the base attitude and speeds and the planned contact mode, against time, with the gait events.
"""

import argparse
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import terrain_map_quality as quality

RADIUS = 0.0925   # tire radius [m]
TRACK = 0.227     # tire y in the base frame [m]
FEET = ("left", "right")
# gauntlet sections (world x)
SECTIONS = (("gentle", 0.8, 7.2), ("hard", 7.8, 17.0), ("brutal", 17.6, 27.1))


def read_csv(path):
    with open(path) as stream:
        header = stream.readline().strip().split(",")
    columns = {name: i for i, name in enumerate(header)}
    data = np.genfromtxt(path, delimiter=",", skip_header=1, dtype=float, usecols=range(1, len(header)))
    phases = np.genfromtxt(path, delimiter=",", skip_header=1, dtype=str, usecols=0)
    return {name: data[:, i - 1] for name, i in columns.items() if i > 0}, phases


def parse_gait_log(path):
    """[(t, gait, reason, text)] from the controller's [TerrainGait] lines."""
    events = []
    pattern = re.compile(r"\[TerrainGait\] t=([0-9.eE+-]+) (\S+) \((\w+)\)(.*)")
    if path.exists():
        for line in path.read_text(errors="replace").splitlines():
            match = pattern.search(line)
            if match:
                events.append((float(match.group(1)), match.group(2), match.group(3), match.group(4).strip(": ")))
    return events


def true_edges(profile_x, profile_h, threshold=0.01, baseline=0.02):
    """Signed steps of at least threshold over baseline along one track: [(x, height)] merged per edge."""
    step = profile_x[1] - profile_x[0]
    k = max(1, int(round(baseline / step)))
    jump = profile_h[k:] - profile_h[:-k]
    edges, i = [], 0
    while i < jump.size:
        if abs(jump[i]) >= threshold:
            j = i
            while j + 1 < jump.size and abs(jump[j + 1]) >= threshold and np.sign(jump[j + 1]) == np.sign(jump[i]):
                j += 1
            best = i + int(np.argmax(np.abs(jump[i:j + 1])))
            total = profile_h[min(j + k, profile_h.size - 1)] - profile_h[i]
            edges.append((profile_x[best] + baseline / 2, total))
            i = j + k
        else:
            i += 1
    return edges


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--prefix", default="run")
    parser.add_argument("--terrain", type=Path,
                        default=quality.ROOT / "description/mujoco/terrains/pineapple_gauntlet.xml")
    parser.add_argument("--edge", type=float, default=0.025, help="True steps from this height must be stepped [m]")
    parser.add_argument("--out", default="gait_report")
    parser.add_argument("--zoom", type=float, nargs=2, action="append", default=[], metavar=("T0", "T1"))
    args = parser.parse_args()
    run = args.run.resolve()
    out = run / args.out
    out.mkdir(exist_ok=True)
    result = json.loads((run / f"{args.prefix}.json").read_text())
    gt, gt_phase = read_csv(run / f"{args.prefix}.csv")
    tr, tr_phase = read_csv(run / f"{args.prefix}_tracking.csv")
    events = parse_gait_log(run / f"{args.prefix}.out")
    if not events:
        events = parse_gait_log(run / f"{args.prefix}.log")
    takeover = result.get("takeover_time") or 0.0
    command = result["command_sequence"]
    stop_time = takeover + command[-1][0] if command else takeover + result.get("hold", 0)

    # ground truth and estimate in time
    gt_t = gt["time"]
    gt_p = np.column_stack([gt["x"], gt["y"], gt["z"]])
    gt_r = Rotation.from_euler("ZYX", np.column_stack([gt["yaw"], gt["pitch"], gt["roll"]]))
    t = tr["t"]
    keep = (t >= takeover) & np.isfinite(tr["obs_base/x"]) & (t <= gt_t[-1])
    t = t[keep]
    est_p = np.column_stack([tr[f"obs_base/{a}"][keep] for a in "xyz"])
    est_r = Rotation.from_euler("ZYX", np.column_stack([tr["obs_base/yaw"][keep], tr["obs_base/pitch"][keep],
                                                        tr["obs_base/roll"][keep]]))
    k = np.clip(np.searchsorted(gt_t, t), 0, gt_t.size - 1)
    world_r = gt_r[k] * est_r.inv()
    world_p = gt_p[k] - world_r.apply(est_p)
    base_x = gt_p[k, 0]
    tires = {}
    for foot in FEET:
        odom = np.column_stack([tr[f"obs_foot/{foot}_tire_center/{a}"][keep] for a in "xyz"])
        tires[foot] = world_r.apply(odom) + world_p
    mode = tr["plan_mode"][keep]
    contact = {"left": np.isin(mode, (2, 3)), "right": np.isin(mode, (1, 3))}

    # stepping decision in time (log), and executed swings (plan mode)
    stepping = np.zeros(t.size, dtype=bool)
    reasons = np.array(["clear"] * t.size, dtype=object)
    for i, (start, gait, reason, _) in enumerate(events):
        end = events[i + 1][0] if i + 1 < len(events) else np.inf
        span = (t >= start) & (t < end)
        stepping[span] = gait != "wheel_drive"
        reasons[span] = reason
    swinging = ~(contact["left"] & contact["right"])

    # true terrain
    x_lo = min(-0.5, float(np.nanmin(base_x)) - 0.5)
    x_hi = float(np.nanmax(base_x)) + 1.0
    raster = quality.true_heights(args.terrain, (x_lo, x_hi), (-0.45, 0.45), step=0.01)
    xs = raster[0]
    profiles = {foot: quality.lookup(raster, xs, np.full_like(xs, sign * TRACK)) for foot, sign in
                (("left", 1.0), ("right", -1.0))}

    # edges: the gait when each tire reached each true step
    edge_rows = []
    for foot in FEET:
        tire_x = tires[foot][:, 0]
        for x_edge, height in true_edges(xs, profiles[foot]):
            if abs(height) < 0.01:
                continue
            reached = np.nonzero(tire_x >= x_edge - RADIUS * 0.5)[0]
            if reached.size == 0:
                continue
            i = reached[0]
            over = (tire_x >= x_edge - RADIUS * 0.5) & (tire_x <= x_edge + RADIUS * 0.5)
            over &= np.arange(t.size) >= i
            over &= t <= t[i] + 3.0
            rolled = bool(np.any(contact[foot][over])) and bool(np.all(contact[foot][over]))
            edge_rows.append(dict(track=foot, x=round(x_edge, 3), height=round(height, 4), t=round(t[i], 2),
                                  decision="trot" if stepping[i] else "wheel", reason=reasons[i],
                                  crossing="rolled" if rolled else "stepped",
                                  must_step=abs(height) >= args.edge))

    # swings
    swing_rows = []
    for foot in FEET:
        c = contact[foot]
        lifts = np.nonzero(c[:-1] & ~c[1:])[0] + 1
        for a in lifts:
            downs = np.nonzero(c[a:])[0]
            if downs.size == 0:
                break
            b = a + downs[0]
            z = tires[foot][a:b, 2]
            x = tires[foot][a:b, 0]
            if z.size < 2:
                continue
            # tire-circle clearance above the true profile over the middle half of the swing (lift-off and
            # touchdown are at zero clearance by definition)
            clearance = np.inf
            quarter = z.size // 4
            for xc, zc in zip(x[quarter:z.size - quarter], z[quarter:z.size - quarter]):
                near = (xs >= xc - RADIUS) & (xs <= xc + RADIUS)
                if np.any(near):
                    d = np.hypot(xs[near] - xc, profiles[foot][near] - zc) - RADIUS
                    clearance = min(clearance, float(np.min(d)))
            x_td = tires[foot][b, 0]
            edges_here = [e for e in true_edges(xs, profiles[foot]) if abs(e[1]) >= 0.01]
            distance = min((abs(x_td - e[0]) for e in edges_here), default=np.inf)
            lift_ground = float(quality.lookup(raster, np.array([tires[foot][a - 1, 0]]),
                                               np.array([tires[foot][a - 1, 1]]))[0])
            land_ground = float(quality.lookup(raster, np.array([x_td]), np.array([tires[foot][b, 1]]))[0])
            swing_rows.append(dict(track=foot, t=round(t[a], 3), duration=round(t[b] - t[a], 3),
                                   x_lift=round(tires[foot][a - 1, 0], 3), x_touchdown=round(x_td, 3),
                                   apex=round(float(np.max(z)) - RADIUS - lift_ground, 4),
                                   step=round(land_ground - lift_ground, 4), clearance=round(clearance, 4),
                                   edge_distance=round(distance, 3), decision="trot" if stepping[a] else "wheel"))

    # tracking
    gt_window = (gt_t >= takeover + 1.0) & (gt_t <= min(stop_time, gt_t[-1]))
    vx = gt["vx_body"][gt_window]
    speed = command[0][1] if command else 0.0
    sections = {}
    for name, lo, hi in SECTIONS:
        sel = gt_window & (gt["x"] >= lo) & (gt["x"] < hi)
        if np.count_nonzero(sel) > 10:
            in_section = (base_x >= lo) & (base_x < hi)
            sections[name] = dict(mean_vx=round(float(np.mean(gt["vx_body"][sel])), 3),
                                  rms_vx_error=round(float(np.sqrt(np.mean((gt["vx_body"][sel] - speed) ** 2))), 3),
                                  trot_fraction=round(float(np.mean(stepping[in_section])), 3)
                                  if np.any(in_section) else None,
                                  max_roll=round(float(np.max(np.abs(gt["roll"][sel]))), 3),
                                  max_pitch=round(float(np.max(np.abs(gt["pitch"][sel]))), 3))
    # base-down incidents: the base below 0.25 m (it rides at about 0.36 m), whether or not the harness saw a fall
    low = (gt["z"] < 0.25) & (gt_t > takeover + 1.0)
    incidents = []
    i = 0
    while i < low.size:
        if low[i]:
            j = i
            while j + 1 < low.size and low[j + 1]:
                j += 1
            k = i + int(np.argmin(gt["z"][i:j + 1]))
            incidents.append(dict(t=round(gt_t[i], 2), x=round(gt["x"][i], 2), min_z=round(gt["z"][k], 3),
                                  seconds=round(gt_t[j] - gt_t[i], 2)))
            i = j + 1
        else:
            i += 1
    moved = []
    for name in (f"{args.prefix}.out", f"{args.prefix}.log"):
        if (run / name).exists():
            moved = re.findall(r"\[TerrainFoothold\] t=([0-9.eE+-]+) (\w+) touchdown moved ([0-9.eE+-]+) m",
                               (run / name).read_text(errors="replace"))
            if moved:
                break
    must = [e for e in edge_rows if e["must_step"]]
    small = [e for e in edge_rows if not e["must_step"]]
    switches = [(round(e[0], 2), e[1], e[2], e[3]) for e in events]
    summary = dict(
        verdict=result.get("verdict"), balance_survived=result.get("balance_survived"),
        sim_seconds=result.get("sim_seconds"), x_reached=round(float(np.max(gt["x"])), 3),
        x_final=round(float(gt["x"][-1]), 3), mean_vx=round(float(np.mean(vx)), 3) if vx.size else None,
        rms_vx_error=round(float(np.sqrt(np.mean((vx - speed) ** 2))), 3) if vx.size else None,
        max_roll=round(float(np.max(np.abs(gt["roll"][gt_window]))), 3) if vx.size else None,
        max_pitch=round(float(np.max(np.abs(gt["pitch"][gt_window]))), 3) if vx.size else None,
        trot_fraction_time=round(float(np.mean(stepping)), 3), switches=len(events),
        must_step_edges=len(must), must_step_reached_in_trot=sum(e["decision"] == "trot" for e in must),
        must_step_stepped_over=sum(e["crossing"] == "stepped" for e in must),
        small_edges=len(small), small_edges_in_trot=sum(e["decision"] == "trot" for e in small),
        swings=len(swing_rows),
        swings_scuffing=sum(s["clearance"] < -0.005 for s in swing_rows),
        median_clearance=round(float(np.median([s["clearance"] for s in swing_rows])), 4) if swing_rows else None,
        touchdowns_within_3cm_of_edge=sum(s["edge_distance"] < 0.03 for s in swing_rows),
        touchdowns_moved_off_corners=len(moved),
        moved_by_median=round(float(np.median([abs(float(m[2])) for m in moved])), 3) if moved else None,
        base_down_incidents=incidents,
        sections=sections, gait_events=switches)
    plain = dict(indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    (out / "summary.json").write_text(json.dumps(summary, **plain) + "\n")
    for name, rows in (("edges", edge_rows), ("swings", swing_rows)):
        if rows:
            keys = list(rows[0])
            lines = [",".join(keys)] + [",".join(str(r[key]) for key in keys) for r in rows]
            (out / f"{name}.csv").write_text("\n".join(lines) + "\n")

    # figure
    fig, axes = plt.subplots(5, 1, figsize=(16, 13), sharex=True,
                             gridspec_kw=dict(height_ratios=(1.4, 1, 1, 1.4, 1)))
    blue, orange, gray = "#2a6fdb", "#e07b1f", "#888888"
    trot_color = "#f2c94c"
    spans = []
    i = 0
    while i < t.size:
        if stepping[i]:
            j = i
            while j + 1 < t.size and stepping[j + 1]:
                j += 1
            spans.append((base_x[i], base_x[j], reasons[i]))
            i = j + 1
        else:
            i += 1
    for ax in axes:
        for lo, hi, _ in spans:
            ax.axvspan(lo, hi, color=trot_color, alpha=0.35, lw=0)
    ax = axes[0]
    ax.plot(xs, profiles["left"], color=blue, lw=1.4, label="left track")
    ax.plot(xs, profiles["right"], color=orange, lw=1.4, label="right track")
    for e in edge_rows:
        if e["must_step"]:
            marker = "v" if e["decision"] == "wheel" else "o"
            ax.plot(e["x"], 0.13 if e["track"] == "left" else 0.12, marker, ms=6,
                    color=blue if e["track"] == "left" else orange, mfc="none" if e["decision"] == "trot" else None)
    for start, gait, reason, text in events:
        if gait != "wheel_drive":
            x_at = np.interp(start, t, base_x)
            ax.text(x_at, 0.145, reason, fontsize=7, rotation=90, va="bottom", ha="center", color="#555555")
    ax.set_ylabel("true height [m]")
    ax.set_ylim(-0.12, 0.2)
    ax.legend(loc="upper left", fontsize=9, ncol=2, frameon=False)
    ax.set_title(f"{run.name}: shaded = trot (supervisor). Markers: steps >= {args.edge * 100:.1f} cm reached in trot "
                 f"(open) or wheel drive (filled)", fontsize=10)
    ax = axes[1]
    gx = gt["x"]
    sel = gt_t >= takeover
    ax.plot(gx[sel], gt["vx_body"][sel], color=blue, lw=0.8, label="vx (true)")
    ax.plot(gx[sel], gt["vy_body"][sel], color=orange, lw=0.6, alpha=0.8, label="vy (true)")
    ax.axhline(speed, color=gray, lw=1, ls="--", label="command")
    ax.set_ylabel("base velocity [m/s]")
    ax.set_ylim(-0.6, 0.8)
    ax.legend(loc="upper left", fontsize=9, ncol=3, frameon=False)
    ax = axes[2]
    ax.plot(gx[sel], np.degrees(gt["roll"][sel]), color=blue, lw=0.8, label="roll")
    ax.plot(gx[sel], np.degrees(gt["pitch"][sel]), color=orange, lw=0.8, label="pitch")
    ax.set_ylabel("attitude [deg]")
    ax.set_ylim(-20, 20)
    ax.legend(loc="upper left", fontsize=9, ncol=2, frameon=False)
    ax = axes[3]
    for foot, color, offset in (("left", blue, 0.0), ("right", orange, -0.25)):
        ax.plot(xs, profiles[foot] + offset, color=color, lw=1.0, alpha=0.6)
        ax.plot(tires[foot][:, 0], tires[foot][:, 2] - RADIUS + offset, color=color, lw=0.8)
        rows = [s for s in swing_rows if s["track"] == foot]
        ax.plot([s["x_touchdown"] for s in rows], [np.interp(s["x_touchdown"], xs, profiles[foot]) + offset
                                                   for s in rows], "|", color="k", ms=6)
    ax.set_ylabel("tire bottom [m]\nleft (top), right (-0.25)")
    ax.set_ylim(-0.45, 0.3)
    ax = axes[4]
    for foot, color in (("left", blue), ("right", orange)):
        rows = [s for s in swing_rows if s["track"] == foot]
        ax.plot([s["x_lift"] for s in rows], [s["clearance"] for s in rows], ".", color=color, ms=4,
                label=f"{foot} mid-swing clearance")
        ax.plot([s["x_lift"] for s in rows], [s["apex"] for s in rows], "x", color=color, ms=3, alpha=0.6,
                label=f"{foot} apex above lift-off")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_ylabel("swing [m]")
    ax.set_ylim(-0.05, 0.2)
    ax.legend(loc="upper left", fontsize=8, ncol=4, frameon=False)
    ax.set_xlabel("world x of the base [m]")
    for name, lo, hi in SECTIONS:
        axes[0].annotate(name, ((lo + hi) / 2, 0.185), ha="center", fontsize=9, color="#333333")
    axes[-1].set_xlim(x_lo, x_hi)
    fig.tight_layout()
    fig.savefig(out / "gait_report.png", dpi=110)
    plt.close(fig)
    for t0, t1 in args.zoom:
        zoom(out / f"zoom_{t0:g}_{t1:g}.png", t0, t1, t, tires, tr, keep, world_r, world_p, raster, gt, events)
    print(json.dumps({key: value for key, value in summary.items() if key != "gait_events"}, **plain))


def zoom(path, t0, t1, t, tires, tr, keep, world_r, world_p, raster, gt, events):
    sel = (t >= t0) & (t <= t1)
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True, gridspec_kw=dict(height_ratios=(1.3, 1.3, 1, 0.6)))
    for ax, foot in zip(axes[:2], FEET):
        plan = np.column_stack([tr[f"plan_foot/{foot}_tire_center/{a}"][keep] for a in "xyz"])
        plan = world_r.apply(plan) + world_p
        w = tires[foot]
        ax.plot(t[sel], w[sel, 2] - RADIUS, lw=1.2, label="tire bottom (estimate in the world)")
        ax.plot(t[sel], plan[sel, 2] - RADIUS, lw=1, ls="--", label="planned tire bottom")
        ax.plot(t[sel], quality.lookup(raster, w[sel, 0], w[sel, 1]), "k", lw=1, label="true ground under the center")
        ax.set_ylabel(f"{foot} [m]")
        ax.legend(fontsize=8, loc="upper left")
        right = ax.twinx()
        right.plot(t[sel], w[sel, 0], color="#999999", lw=0.7)
        right.set_ylabel("tire x [m]", color="#777777")
    ax = axes[2]
    g = (gt["time"] >= t0) & (gt["time"] <= t1)
    ax.plot(gt["time"][g], np.degrees(gt["roll"][g]), label="roll [deg]")
    ax.plot(gt["time"][g], np.degrees(gt["pitch"][g]), label="pitch [deg]")
    ax.plot(gt["time"][g], 10 * gt["vx_body"][g], label="vx x10 [m/s]")
    ax.plot(gt["time"][g], 10 * gt["vy_body"][g], label="vy x10 [m/s]")
    ax.set_ylim(-20, 20)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, ncol=4, loc="upper left")
    ax = axes[3]
    mode = tr["plan_mode"][keep]
    ax.plot(t[sel], mode[sel], ".", ms=2)
    ax.set_yticks((1, 2, 3), ("left swings", "right swings", "both down"))
    for start, gait, reason, _ in events:
        if t0 <= start <= t1:
            for a in axes:
                a.axvline(start, color="#c0392b" if gait != "wheel_drive" else "#2e86c1", lw=0.8)
            axes[0].text(start, axes[0].get_ylim()[1], f" {gait} ({reason})", fontsize=7, va="top", rotation=90)
    ax.set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


if __name__ == "__main__":
    main()
