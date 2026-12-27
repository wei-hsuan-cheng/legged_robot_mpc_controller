#!/usr/bin/env python3
"""Compare sideways push recoveries with and without the terrain gait supervisor's balance trigger.

Each run is a pineapple_perception_demo.py directory (--scene flat --wrench-sequence ...). For every run: the verdict,
the largest sideways speed, roll and drop of the base after the first push, the base's sideways travel, the time until
the sideways speed stays below 0.1 m/s, and the controller's [TerrainGait] decisions. Plots the base's sideways speed,
roll and height after takeover, one row per run, aligned in time.

  python push_balance_report.py <run dir> [<run dir> ...] --out <png>
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from gait_switch_report import parse_gait_log, read_csv


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    rows = []
    for run in args.runs:
        result = json.loads((run / "run.json").read_text())
        gt, _ = read_csv(run / "run.csv")
        t0 = result["takeover_time"]
        push = t0 + result.get("wrench_delay", 6.0)
        events = parse_gait_log(run / "run.log") or parse_gait_log(run / "run.out")
        t = gt["time"] - t0
        after = gt["time"] >= push
        vy = gt["vy_body"]
        calm = np.nonzero(after & (np.abs(vy) > 0.1))[0]
        settle = float(gt["time"][calm[-1]] - push) if calm.size else 0.0
        row = dict(run=run.name, verdict=result.get("verdict"), survived=result.get("balance_survived"),
                   max_vy=round(float(np.max(np.abs(vy[after]))), 3),
                   max_roll_deg=round(float(np.degrees(np.max(np.abs(gt["roll"][after])))), 1),
                   min_z=round(float(np.min(gt["z"][after])), 3),
                   lateral_travel=round(float(np.ptp(gt["y"][after])), 3),
                   last_fast_sideways_s=round(settle, 2),
                   decisions=[(round(e[0] - t0, 2), e[1], e[2]) for e in events])
        rows.append(row)
        label = f"{run.name} ({row['verdict']})"
        axes[0].plot(t, vy, lw=0.9, label=label)
        axes[1].plot(t, np.degrees(gt["roll"]), lw=0.9, label=label)
        axes[2].plot(t, gt["z"], lw=0.9, label=label)
        for start, gait, reason, _ in events:
            if gait != "wheel_drive":
                axes[0].axvline(start - t0, lw=0.6, ls=":", color=axes[0].lines[-1].get_color())
    axes[0].set_ylabel("sideways speed [m/s]")
    axes[1].set_ylabel("roll [deg]")
    axes[2].set_ylabel("base height [m]")
    axes[2].set_xlabel("time after takeover [s] (dotted: supervisor switches to trot)")
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
