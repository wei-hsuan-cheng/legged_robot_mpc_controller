#!/usr/bin/env python3
"""Does stepping degrade the perceived terrain? Map quality on the tire tracks ahead, per map, split by gait.

For each recorded map (maps.npz from extract_terrain_maps.py) of each run, moved to the world with the ground-truth
and estimated base poses of its stamp (terrain_map_quality.py), on both tire tracks 0.15-1.5 m ahead:
  error    the map's height minus the true height, after removing the map's offset under the tires (the MPC reads
           heights relative to the ground under the tires), median and p95 of |error|;
  jitter   how much the relative heights changed since the previous map at the same world point (median, p95);
  offset   |the map's offset under the tires|: where the map has the ground the tires stand on, against the truth;
  flips    the share of cells whose planar classification changed since the previous map;
  edges    jumps over 8 cm along each track (what the gait supervisor and step planner look for): false (the map
           jumps >= 2.5 cm where the truth jumps < 1.5 cm) and missed (the truth jumps >= 2.5 cm, the map < 1.5 cm),
           per meter of track, averaged over the maps (the other metrics: medians over the maps).
A map counts as stepping when the planned schedule had a swing within 0.5 s before its stamp (run_tracking.csv).

  python3 map_gait_quality.py --out <dir> <run dir> [<run dir> ...]
"""

import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import terrain_map_quality as quality  # noqa: E402

TRACK, BAND, AHEAD = quality.TRACK, quality.BAND, quality.AHEAD
SECTIONS = (("start", -1.0, 0.8), ("gentle", 0.8, 7.2), ("hard", 7.8, 17.0), ("brutal", 17.6, 27.1))


def read_csv(path):
    names = path.open().readline().strip().split(",")
    data = np.genfromtxt(path, delimiter=",", skip_header=1, usecols=range(1, len(names)))
    return {name: data[:, i - 1] for i, name in enumerate(names) if i > 0}


def track_jumps(ahead, values, baseline=0.08, step=0.02):
    """Jump over the baseline at each sample of a profile resampled on a regular grid ahead."""
    grid = np.arange(AHEAD[0], AHEAD[1] - baseline + 1e-9, step)
    order = np.argsort(ahead)
    a, v = ahead[order], values[order]
    ok = np.isfinite(v)
    if ok.sum() < 4:
        return grid, np.full(grid.size, np.nan)
    h0 = np.interp(grid, a[ok], v[ok], left=np.nan, right=np.nan)
    h1 = np.interp(grid + baseline, a[ok], v[ok], left=np.nan, right=np.nan)
    return grid, h1 - h0


def analyze(run, raster):
    maps = np.load(run / "maps.npz")
    stamps, centers, res = maps["stamps"], maps["centers"], float(maps["resolution"])
    elevation, planar = maps["elevation"], maps["plane_classification"]
    rows, cols = elevation.shape[1:]
    est = maps["estimated_pose"]
    est_t, est_p, est_r = est[:, 0], est[:, 1:4], Rotation.from_quat(est[:, 4:8])
    gt = np.genfromtxt(run / "run.csv", delimiter=",", names=True, dtype=None, encoding=None)
    gt_t = gt["time"].astype(float)
    gt_p = np.column_stack([gt["x"], gt["y"], gt["z"]]).astype(float)
    gt_r = Rotation.from_euler("xyz", np.column_stack([gt["roll"], gt["pitch"], gt["yaw"]]).astype(float))
    tr = read_csv(run / "run_tracking.csv")
    swing_t = tr["t"][tr["plan_mode"] != 3]
    ii, jj = np.meshgrid(np.arange(rows), np.arange(cols), indexing="ij")
    out, previous = [], None
    for k, t in enumerate(stamps):
        if t < max(gt_t[0], est_t[0]) or t > min(gt_t[-1], est_t[-1]):
            previous = None
            continue
        pw, rw = quality.interpolate_pose(gt_t, gt_p, gt_r, t)
        po, ro = quality.interpolate_pose(est_t, est_p, est_r, t)
        r_wo = rw * ro.inv()
        p_wo = pw - r_wo.apply(po)
        ox = centers[k, 0] + (rows - 1) / 2 * res - ii * res
        oy = centers[k, 1] + (cols - 1) / 2 * res - jj * res
        z = elevation[k].astype(float)
        world = r_wo.apply(np.column_stack([ox.ravel(), oy.ravel(), np.nan_to_num(z.ravel())])) + p_wo
        wx, wy = world[:, 0].reshape(rows, cols), world[:, 1].reshape(rows, cols)
        wz = np.where(np.isfinite(z), world[:, 2].reshape(rows, cols), np.nan)
        truth = quality.lookup(raster, wx, wy)
        yaw = rw.as_euler("xyz")[2]
        dx, dy = wx - pw[0], wy - pw[1]
        ahead = np.cos(yaw) * dx + np.sin(yaw) * dy
        side = -np.sin(yaw) * dx + np.cos(yaw) * dy
        under = (np.abs(ahead) < 0.12) & (np.abs(np.abs(side) - TRACK) < BAND)
        bias = np.nanmedian((wz - truth)[under]) if np.isfinite((wz - truth)[under]).any() else 0.0
        rel = wz - bias
        roi = (ahead > AHEAD[0]) & (ahead < AHEAD[1]) & (np.abs(np.abs(side) - TRACK) < BAND)
        e = (rel - truth)[roi]
        e = e[np.isfinite(e)]
        row = {"t": t, "x": pw[0], "stepping": bool(np.any((swing_t > t - 0.5) & (swing_t <= t))),
               "offset": abs(bias),
               "error_med": np.median(np.abs(e)) if e.size else np.nan,
               "error_p95": np.percentile(np.abs(e), 95) if e.size else np.nan,
               "jitter_med": np.nan, "jitter_p95": np.nan, "flips": np.nan, "false_edges": 0.0, "missed_edges": 0.0}
        if previous is not None:
            # the previous map at this map's cells: world -> its odom -> its grid
            pr_wo, pp_wo, prel, pplanar, pcenter = previous
            back = pr_wo.inv().apply(np.column_stack([wx[roi], wy[roi], np.zeros(roi.sum())]) - pp_wo)
            pi = np.rint((pcenter[0] + (rows - 1) / 2 * res - back[:, 0]) / res).astype(int)
            pj = np.rint((pcenter[1] + (cols - 1) / 2 * res - back[:, 1]) / res).astype(int)
            inside = (pi >= 0) & (pi < rows) & (pj >= 0) & (pj < cols)
            d = np.full(roi.sum(), np.nan)
            f = np.full(roi.sum(), np.nan)
            d[inside] = rel[roi][inside] - prel[pi[inside], pj[inside]]
            f[inside] = planar[k][roi][inside] != pplanar[pi[inside], pj[inside]]
            ok = np.isfinite(d)
            if ok.any():
                row["jitter_med"] = np.median(np.abs(d[ok]))
                row["jitter_p95"] = np.percentile(np.abs(d[ok]), 95)
            okf = np.isfinite(f) & np.isfinite(planar[k][roi])
            if okf.any():
                row["flips"] = float(np.mean(f[okf]))
        meters = 0.0
        for s in (TRACK, -TRACK):
            line = (np.abs(side - s) < res) & (ahead > AHEAD[0] - 0.05) & (ahead < AHEAD[1] + 0.05)
            grid, mj = track_jumps(ahead[line], rel[line])
            _, tj = track_jumps(ahead[line], truth[line])
            ok = np.isfinite(mj) & np.isfinite(tj)
            meters += 0.02 * ok.sum()
            # allow the riser to be a cell off in either direction
            tmax = np.maximum.reduce([np.abs(np.roll(tj, r)) for r in (-1, 0, 1)])
            mmax = np.maximum.reduce([np.abs(np.roll(mj, r)) for r in (-1, 0, 1)])
            row["false_edges"] += np.sum(ok & (np.abs(mj) >= 0.025) & (tmax < 0.015))
            row["missed_edges"] += np.sum(ok & (np.abs(tj) >= 0.025) & (mmax < 0.015))
        row["false_edges"] = row["false_edges"] / max(meters, 1e-9)
        row["missed_edges"] = row["missed_edges"] / max(meters, 1e-9)
        out.append(row)
        previous = (r_wo, p_wo, np.where(np.isfinite(z), rel, np.nan), planar[k].astype(float), centers[k])
    return {key: np.array([r[key] for r in out], dtype=float) for key in out[0]}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--terrain", type=Path,
                        default=quality.ROOT / "description/mujoco/terrains/pineapple_gauntlet.xml")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    raster = quality.true_heights(args.terrain.resolve(), (-1.5, 31.0), (-0.8, 0.8))
    metrics = ("offset", "error_med", "error_p95", "jitter_med", "jitter_p95", "flips", "false_edges",
               "missed_edges")
    summary, tables = {}, {}
    for run in args.runs:
        table = analyze(run.resolve(), raster)
        tables[run.name] = table
        for name, lo, hi in SECTIONS:
            for stepping in (False, True):
                sel = (table["x"] >= lo) & (table["x"] < hi) & (table["stepping"] == stepping)
                if sel.sum() < 5:
                    continue
                key = f"{run.name} {name} {'stepping' if stepping else 'rolling'}"
                summary[key] = {"maps": int(sel.sum())}
                for m in metrics:
                    v = table[m][sel]
                    v = v[np.isfinite(v)]
                    average = np.mean if m.endswith("edges") else np.median
                    summary[key][m] = float(average(v)) if v.size else None
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    header = f"{'run section gait':42s} {'maps':>4s} " + " ".join(f"{m:>12s}" for m in metrics)
    print(header)
    for key, row in summary.items():
        print(f"{key:42s} {row['maps']:4d} " + " ".join(
            f"{(100 * row[m] if m.startswith(('offset', 'error', 'jitter', 'flips')) else row[m]):12.2f}"
            if row[m] is not None else f"{'-':>12s}" for m in metrics))
    print("(offset, error and jitter in cm, flips in %: medians over the maps; edges per meter of track: means)")

    fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True, constrained_layout=True)
    for c, (name, table) in enumerate(tables.items()):
        color = f"C{c}"
        for stepping, marker in ((False, "."), (True, "x")):
            sel = table["stepping"] == stepping
            label = f"{name}, {'stepping' if stepping else 'rolling'}"
            axes[0].plot(table["x"][sel], 100 * table["error_p95"][sel], marker, color=color, ms=3, label=label)
            axes[1].plot(table["x"][sel], 100 * table["jitter_p95"][sel], marker, color=color, ms=3)
            axes[2].plot(table["x"][sel], 100 * table["flips"][sel], marker, color=color, ms=3)
            axes[3].plot(table["x"][sel], table["false_edges"][sel], marker, color=color, ms=3)
    axes[0].set_ylabel("p95 |height error|\n[cm]")
    axes[1].set_ylabel("p95 change since\nthe last map [cm]")
    axes[2].set_ylabel("planar flag flips\nsince the last map [%]")
    axes[3].set_ylabel("false edges\n[per m of track]")
    axes[3].set_xlabel("true base x [m] (gauntlet sections shaded)")
    axes[0].legend(loc="upper left", frameon=False, fontsize=8, ncol=2)
    for ax in axes:
        for _, lo, hi in SECTIONS[1:]:
            ax.axvspan(lo, hi, color="0.93", zorder=0)
        ax.grid(alpha=0.3)
    fig.suptitle(f"Perceived terrain on the tire tracks {AHEAD[0]}-{AHEAD[1]} m ahead, per map: rolling (dots) and "
                 "stepping (crosses)")
    fig.savefig(args.out / "map_gait_quality.png", dpi=140)
    print(f"wrote {args.out / 'map_gait_quality.png'}")


if __name__ == "__main__":
    main()
