#!/usr/bin/env python3
"""Base-state estimate against ground truth: kino + IMU (mode 1) vs kino + IMU + LiDAR (mode 2), same blind MPC.

For each pineapple_perception_demo.py directory (run.csv ground truth, run_tracking.csv estimate in world axes, run.json,
run.log), the odom frame is fixed to the world at takeover (planar pose and height), and the errors are ground truth
minus the estimate moved by that pose. With LiDAR the filter forgets its absolute height on purpose (heightGauge(),
logged per scan as "gauge"): the height error is also shown without that common shift ("local"), which is what the
robot's own frame keeps.

  python3 estimation_report.py --out <png> NAME=<run dir> [NAME=<run dir> ...]

Prints one row of statistics per run:
  xy drift max / end        planar position error [m]
  z rms / max               height error [m] (local: without the forgotten height)
  2 s drift (x, y, z)       largest change of the position error within 2 s: what a local map sees [m]
  v rms (x, y, z)           velocity error, world axes [m/s]
  v noise (x, y, z)         std of the velocity error minus its 0.25 s moving average [m/s]
  roll/pitch/yaw rms        attitude error [deg]
  lidar                     fixes per second, rank histogram, median/p95 matching time [ms]
"""

import argparse
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({"font.family": "DejaVu Sans", "mathtext.fontset": "cm", "font.size": 10})
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd"]
STYLES = ["--", "-", "-.", ":"]


def read_csv(path, columns=None):
    names = path.open().readline().strip().split(",")
    wanted = [i for i, n in enumerate(names) if columns is None or n in columns]
    data = np.genfromtxt(path, delimiter=",", skip_header=1, usecols=wanted)
    return {names[i]: data[:, k] for k, i in enumerate(wanted)}


def unwrap(a):
    return np.unwrap(a)


def moving_average(x, n):
    if n < 2:
        return x
    kernel = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(pad, kernel, mode="valid")


def window_drift(t, e, window):
    """Largest |e(t2) - e(t1)| with t2 - t1 <= window."""
    best, j = 0.0, 0
    for i in range(t.size):
        while t[i] - t[j] > window:
            j += 1
        seg = e[j:i + 1]
        best = max(best, abs(e[i] - seg.min()), abs(e[i] - seg.max()))
    return best


def lidar_log(path):
    stamps, gauge, rank, ms, fix = [], [], [], [], []
    pattern = re.compile(r"\[LidarOdometry\] t=([\d.]+) .* rank (\d) .* gauge ([-\d.]+) ms ([\d.]+) map \d+ fix (\d)")
    if path.exists():
        for line in path.open(errors="replace"):
            m = pattern.search(line)
            if m:
                stamps.append(float(m.group(1)))
                rank.append(int(m.group(2)))
                gauge.append(float(m.group(3)))
                ms.append(float(m.group(4)))
                fix.append(int(m.group(5)))
    return {k: np.array(v) for k, v in
            dict(t=stamps, gauge=gauge, rank=rank, ms=ms, fix=fix).items()}


def analyse(run):
    result = json.loads((run / "run.json").read_text())
    gt = read_csv(run / "run.csv", {"time", "x", "y", "z", "roll", "pitch", "yaw"})
    cols = {"t"} | {f"obs_base/{a}" for a in ("x", "y", "z", "yaw", "pitch", "roll", "vx", "vy", "vz")}
    tr = read_csv(run / "run_tracking.csv", cols)
    takeover = result.get("takeover_time") or 0.0
    t = tr["t"]
    keep = (t >= takeover) & np.isfinite(tr["obs_base/x"]) & (t <= gt["time"][-1])
    t = t[keep]
    k = np.clip(np.searchsorted(gt["time"], t), 0, gt["time"].size - 1)
    g = {a: gt[a][k] for a in ("x", "y", "z", "roll", "pitch")}
    g["yaw"] = unwrap(gt["yaw"])[k]
    e = {a: tr[f"obs_base/{a}"][keep] for a in ("x", "y", "z", "pitch", "roll", "vx", "vy", "vz")}
    e["yaw"] = unwrap(tr["obs_base/yaw"][keep])
    # odom fixed to the world at takeover: planar pose and height
    yaw0 = g["yaw"][0] - e["yaw"][0]
    c, s = np.cos(yaw0), np.sin(yaw0)
    wx = g["x"][0] + c * (e["x"] - e["x"][0]) - s * (e["y"] - e["y"][0])
    wy = g["y"][0] + s * (e["x"] - e["x"][0]) + c * (e["y"] - e["y"][0])
    wz = g["z"][0] + (e["z"] - e["z"][0])
    wvx = c * e["vx"] - s * e["vy"]
    wvy = s * e["vx"] + c * e["vy"]
    # ground-truth world velocity: central differences of the 100 Hz pose
    gtt = gt["time"]
    gv = {a: np.gradient(gt[a], gtt)[k] for a in ("x", "y", "z")}
    lid = lidar_log(run / "run.log")
    gauge = np.interp(t, lid["t"], lid["gauge"]) if lid["t"].size else np.zeros_like(t)
    gauge0 = gauge[0]
    out = dict(result=result, t=t, gx=g["x"], gz=g["z"],
               ex=g["x"] - wx, ey=g["y"] - wy, ez=g["z"] - wz,
               ez_local=g["z"] - (wz - (gauge - gauge0)),
               evx=gv["x"] - wvx, evy=gv["y"] - wvy, evz=gv["z"] - e["vz"],
               eroll=np.degrees(g["roll"] - e["roll"]), epitch=np.degrees(g["pitch"] - e["pitch"]),
               eyaw=np.degrees((g["yaw"] - g["yaw"][0]) - (e["yaw"] - e["yaw"][0])),
               gauge=gauge - gauge0, lidar=lid)
    return out


def stats(r):
    t = r["t"]
    dt = np.median(np.diff(t))
    n = max(1, int(round(0.25 / dt)))
    xy = np.hypot(r["ex"], r["ey"])
    row = dict(
        xy_max=xy.max(), xy_end=xy[-1],
        z_rms=np.sqrt(np.mean(r["ez"] ** 2)), z_max=np.abs(r["ez"]).max(),
        zl_rms=np.sqrt(np.mean(r["ez_local"] ** 2)), zl_max=np.abs(r["ez_local"]).max(),
        d2=[window_drift(t, r[a], 2.0) for a in ("ex", "ey", "ez_local")],
        v_rms=[np.sqrt(np.mean(r[a] ** 2)) for a in ("evx", "evy", "evz")],
        v_noise=[np.std(r[a] - moving_average(r[a], n)) for a in ("evx", "evy", "evz")],
        att=[np.sqrt(np.mean((r[a] - r[a].mean()) ** 2)) if a == "eyaw" else np.sqrt(np.mean(r[a] ** 2))
             for a in ("eroll", "epitch", "eyaw")],
        gauge_end=r["gauge"][-1])
    lid = r["lidar"]
    if lid["t"].size:
        span = max(lid["t"][-1] - lid["t"][0], 1e-9)
        row["lidar"] = (f"{lid['fix'].sum() / span:.1f} fix/s, rank " +
                        "/".join(str(int((lid['rank'] == q).sum())) for q in range(4)) +
                        f", {np.median(lid['ms']):.0f}/{np.percentile(lid['ms'], 95):.0f} ms")
    else:
        row["lidar"] = "off"
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", metavar="NAME=DIR")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--title", default="Base-state estimate vs ground truth")
    args = parser.parse_args()
    runs = [(item.split("=", 1)[0], Path(item.split("=", 1)[1]).resolve()) for item in args.runs]
    results = [(name, analyse(path)) for name, path in runs]

    print(f"{'run':10s} {'xy max':>7s} {'xy end':>7s} {'z rms':>6s} {'z max':>6s} {'zloc rms':>8s} {'zloc max':>8s} "
          f"{'2s drift x/y/z [cm]':>20s} {'v rms x/y/z [cm/s]':>20s} {'v noise x/y/z [cm/s]':>21s} "
          f"{'att rms r/p/y [deg]':>20s} {'gauge':>6s}  lidar")
    for name, r in results:
        s = stats(r)
        print(f"{name:10s} {s['xy_max']:7.3f} {s['xy_end']:7.3f} {s['z_rms']:6.3f} {s['z_max']:6.3f} "
              f"{s['zl_rms']:8.3f} {s['zl_max']:8.3f} "
              f"{'/'.join(f'{100 * v:.1f}' for v in s['d2']):>20s} {'/'.join(f'{100 * v:.1f}' for v in s['v_rms']):>20s} "
              f"{'/'.join(f'{100 * v:.2f}' for v in s['v_noise']):>21s} "
              f"{'/'.join(f'{v:.2f}' for v in s['att']):>20s} {s['gauge_end']:6.3f}  {s['lidar']}")

    fig, axes = plt.subplots(5, 1, figsize=(11, 12.5), sharex=True, constrained_layout=True)
    for i, (name, r) in enumerate(results):
        color, style = COLORS[i % len(COLORS)], STYLES[i % len(STYLES)]
        t = r["t"] - r["t"][0]
        if i == 0:
            axes[0].plot(t, r["gx"], color="0.35", lw=1.2, label="base x")
            axes[0].plot(t, 10 * r["gz"], color="0.65", lw=1.2, label="base z x 10")
        axes[1].plot(t, 100 * np.hypot(r["ex"], r["ey"]), color=color, ls=style, lw=1.3, label=name)
        axes[2].plot(t, 100 * r["ez"], color=color, ls=style, lw=1.3, label=f"{name}: absolute")
        if np.any(r["gauge"] != 0.0):
            axes[2].plot(t, 100 * r["ez_local"], color=color, ls=":", lw=1.6, label=f"{name}: local (no forgotten height)")
        axes[3].plot(t, 100 * r["evx"], color=color, ls=style, lw=0.9, alpha=0.85, label=name)
        axes[4].plot(t, 100 * r["evz"], color=color, ls=style, lw=0.9, alpha=0.85, label=name)
    axes[0].set_ylabel("ground truth\n[m]")
    axes[1].set_ylabel("planar position\nerror [cm]")
    axes[2].set_ylabel("height error\n[cm]")
    axes[3].set_ylabel("forward velocity\nerror [cm/s]")
    axes[4].set_ylabel("vertical velocity\nerror [cm/s]")
    axes[4].set_xlabel("time since takeover [s]")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left", frameon=False, fontsize=9, ncol=2)
    axes[0].set_title(args.title)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
