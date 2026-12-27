#!/usr/bin/env python3
"""Odometry drift of Pineapple gauntlet runs: the estimated base position against ground truth.

For each pineapple_perception_demo.py directory (run.csv ground truth, run_tracking.csv estimate, run.json), the odom
frame is fixed to the world at takeover (planar pose), and the drift is the ground-truth base position minus the
estimate moved by that pose. Along-track drift (world x, the gauntlet's direction) grows when a tire spins against a
riser: the tread speed reads as base speed, and the estimate runs ahead. A slide is a change of the along-track drift
by more than --slide within one second.

  python3 odometry_drift_report.py --out <png> [--label NAME=GROUP ...] <run dir> [<run dir> ...]

Prints one row per run and writes the drift against the base's world x, one line per run, colored by group.
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SECTIONS = (("gentle", 0.8, 7.2), ("hard", 7.8, 17.0), ("brutal", 17.6, 27.1))


def read_csv(path):
    names = path.open().readline().strip().split(",")
    data = np.genfromtxt(path, delimiter=",", skip_header=1, usecols=range(1, len(names)))
    return {name: data[:, i - 1] for i, name in enumerate(names) if i > 0}


def drift(run):
    result = json.loads((run / "run.json").read_text())
    gt = read_csv(run / "run.csv")
    tr = read_csv(run / "run_tracking.csv")
    takeover = result.get("takeover_time") or 0.0
    t = tr["t"]
    keep = (t >= takeover) & np.isfinite(tr["obs_base/x"]) & (t <= gt["time"][-1])
    t = t[keep]
    k = np.clip(np.searchsorted(gt["time"], t), 0, gt["time"].size - 1)
    gx, gy = gt["x"][k], gt["y"][k]
    ex, ey, eyaw = tr["obs_base/x"][keep], tr["obs_base/y"][keep], tr["obs_base/yaw"][keep]
    yaw0 = gt["yaw"][k[0]] - eyaw[0]
    c, s = np.cos(yaw0), np.sin(yaw0)
    wx = gx[0] + c * (ex - ex[0]) - s * (ey - ey[0])
    wy = gy[0] + s * (ex - ex[0]) + c * (ey - ey[0])
    return result, t, gx, gx - wx, gy - wy


def slides(t, along, threshold):
    """(start index, change) of each one-second change of the along-track drift larger than threshold."""
    events, i = [], 0
    while i < t.size:
        j = np.searchsorted(t, t[i] + 1.0)
        if j >= t.size:
            break
        window = along[i:j + 1]
        change = window[np.argmax(np.abs(window - along[i]))] - along[i]
        if abs(change) > threshold:
            events.append((i, change))
            i = j
        else:
            i += 1
    return events


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--label", action="append", default=[], metavar="NAME=GROUP",
                        help="Group of a run directory name (default: the name)")
    parser.add_argument("--slide", type=float, default=0.05, help="Along-track drift change in 1 s that is a slide [m]")
    args = parser.parse_args()
    groups = dict(item.split("=", 1) for item in args.label)
    colors = {}
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True, constrained_layout=True)
    print(f"{'run':24s} {'group':14s} {'verdict':12s} {'x end':>6s} {'drift max':>9s} {'drift end':>9s} "
          f"{'slides':>6s} {'largest':>7s} {'roll':>5s} {'pitch':>5s}  per section max |along| [m]")
    for run in args.runs:
        run = run.resolve()
        result, t, x, along, lateral = drift(run)
        group = groups.get(run.name, run.name)
        color = colors.setdefault(group, f"C{len(colors)}")
        total = np.hypot(along, lateral)
        events = slides(t, along, args.slide)
        per = []
        for name, lo, hi in SECTIONS:
            span = (x >= lo) & (x <= hi)
            per.append(f"{name} {np.abs(along[span]).max():.3f}" if span.any() else f"{name} -")
        print(f"{run.name:24s} {group:14s} {result.get('verdict', '?'):12s} {x[-1]:6.2f} {total.max():9.3f} "
              f"{total[-1]:9.3f} {len(events):6d} {max([abs(r) for _, r in events], default=0.0):7.3f} "
              f"{result.get('max_roll', np.nan):5.2f} {result.get('max_pitch', np.nan):5.2f}  " + ", ".join(per))
        axes[0].plot(x, along, color=color, lw=1.0, alpha=0.85, label=group)
        axes[1].plot(x, lateral, color=color, lw=1.0, alpha=0.85, label=group)
        for i, _ in events:
            axes[0].plot(x[i], along[i], "v", color=color, ms=5)
    for ax in axes:
        for _, lo, hi in SECTIONS:
            ax.axvspan(lo, hi, color="0.92", zorder=0)
        ax.grid(alpha=0.3)
    handles, labels = axes[0].get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    axes[0].legend(unique.values(), unique.keys(), loc="upper left", frameon=False)
    axes[0].set_ylabel("along-track drift [m]\n(ground truth - estimate)")
    axes[1].set_ylabel("lateral drift [m]")
    axes[1].set_xlabel("base x in the world [m] (gauntlet sections shaded)")
    axes[0].set_title("Odometry drift on the gauntlet; triangles: slides (drift change > %.0f cm in 1 s)" %
                      (100 * args.slide))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
