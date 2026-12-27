#!/usr/bin/env python3
"""Compare recorded perception maps with the scene's true terrain: statistics, snapshots and tire-track profiles.

Inputs: maps.npz from extract_terrain_maps.py and the run's ground-truth CSV (<prefix>.csv of wb_id_walk_test.py).
The map lives in the estimated odom frame; each map is moved to the world with the ground-truth and estimated base
poses of its stamp. The MPC reads heights relative to the ground under the tires, so the error is also given after
removing each map's offset near the tires ("relative").

  python terrain_map_quality.py <run dir> [--csv run.csv] [--maps maps.npz] [--terrain <terrain mjcf>]
      [--at 3.3 5.9 8.5 11.2]   # world x of the snapshots
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
TRACK = 0.227      # tire y in the base frame [m]
BAND = 0.06        # tire-track half width for statistics [m]
AHEAD = (0.15, 1.5)  # analyzed distance ahead of the base [m]


def true_heights(terrain, x_range, y_range, step=0.01):
    """Ground-truth height raster by casting rays straight down onto the terrain and the floor."""
    xml = f"""<mujoco><compiler angle="radian"/>
      <asset><material name="studio_terrain"/></asset>
      <worldbody><geom name="floor" type="plane" size="0 0 0.05"/></worldbody>
      <include file="{terrain}"/></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    xs = np.arange(x_range[0], x_range[1] + step / 2, step)
    ys = np.arange(y_range[0], y_range[1] + step / 2, step)
    z = np.empty((xs.size, ys.size))
    geom = np.zeros(1, dtype=np.int32)
    down = np.array([0.0, 0.0, -1.0])
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            d = mujoco.mj_ray(model, data, np.array([x, y, 2.0]), down, None, 1, -1, geom)
            z[i, j] = 2.0 - d if d >= 0 else np.nan
    return xs, ys, z, step


def lookup(raster, x, y):
    xs, ys, z, step = raster
    i = np.clip(np.rint((x - xs[0]) / step).astype(int), 0, xs.size - 1)
    j = np.clip(np.rint((y - ys[0]) / step).astype(int), 0, ys.size - 1)
    return z[i, j]


def interpolate_pose(times, positions, rotations, t):
    k = int(np.clip(np.searchsorted(times, t), 1, len(times) - 1))
    a = (t - times[k - 1]) / max(times[k] - times[k - 1], 1e-9)
    p = (1 - a) * positions[k - 1] + a * positions[k]
    return p, rotations[k - 1 if a < 0.5 else k]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--csv", default="run.csv")
    parser.add_argument("--maps", default="maps.npz")
    parser.add_argument("--terrain", type=Path, default=ROOT / "description/mujoco/terrains/pineapple_gauntlet.xml")
    parser.add_argument("--at", type=float, nargs="*", default=None, help="World x of the snapshot maps")
    parser.add_argument("--out", default="map_quality")
    args = parser.parse_args()
    out = args.run / args.out
    out.mkdir(exist_ok=True)

    maps = np.load(args.run / args.maps)
    stamps, centers, res = maps["stamps"], maps["centers"], float(maps["resolution"])
    elevation = maps["elevation"]
    planar = maps["plane_classification"] if "plane_classification" in maps else None
    labels = maps["segmentation"] if "segmentation" in maps else None
    rows, cols = elevation.shape[1:]
    est = maps["estimated_pose"]
    est_t, est_p, est_r = est[:, 0], est[:, 1:4], Rotation.from_quat(est[:, 4:8])

    gt = np.genfromtxt(args.run / args.csv, delimiter=",", names=True, dtype=None, encoding=None)
    gt_t = gt["time"].astype(float)
    gt_p = np.column_stack([gt["x"], gt["y"], gt["z"]]).astype(float)
    gt_r = Rotation.from_euler("xyz", np.column_stack([gt["roll"], gt["pitch"], gt["yaw"]]).astype(float))

    raster = true_heights(args.terrain.resolve(), (gt_p[:, 0].min() - 1.0, gt_p[:, 0].max() + 3.0),
                          (gt_p[:, 1].min() - 1.5, gt_p[:, 1].max() + 1.5))

    ii, jj = np.meshgrid(np.arange(rows), np.arange(cols), indexing="ij")
    rowsx = []
    snapshots = {}
    for k, t in enumerate(stamps):
        if t < gt_t[0] or t > gt_t[-1] or t < est_t[0] or t > est_t[-1]:
            continue
        pw, rw = interpolate_pose(gt_t, gt_p, gt_r, t)
        po, ro = interpolate_pose(est_t, est_p, est_r, t)
        # world <- odom = (world <- base, true) (odom <- base, estimated)^-1
        r_wo = rw * ro.inv()
        p_wo = pw - r_wo.apply(po)
        ox = centers[k, 0] + (rows - 1) / 2 * res - ii * res
        oy = centers[k, 1] + (cols - 1) / 2 * res - jj * res
        z = elevation[k].astype(float)
        cells = np.column_stack([ox.ravel(), oy.ravel(), np.nan_to_num(z.ravel())])
        world = r_wo.apply(cells) + p_wo
        wx, wy = world[:, 0].reshape(rows, cols), world[:, 1].reshape(rows, cols)
        wz = np.where(np.isfinite(z), world[:, 2].reshape(rows, cols), np.nan)
        truth = lookup(raster, wx, wy)
        error = wz - truth
        # base-frame (true) coordinates of each cell: along the heading and across it
        yaw = rw.as_euler("xyz")[2]
        dx, dy = wx - pw[0], wy - pw[1]
        ahead = np.cos(yaw) * dx + np.sin(yaw) * dy
        side = -np.sin(yaw) * dx + np.cos(yaw) * dy
        under = (np.abs(ahead) < 0.12) & (np.abs(np.abs(side) - TRACK) < BAND)
        bias = np.nanmedian(error[under]) if np.isfinite(error[under]).any() else np.nan
        roi = (ahead > AHEAD[0]) & (ahead < AHEAD[1]) & (np.abs(np.abs(side) - TRACK) < BAND)
        e = error[roi]
        known = np.isfinite(e)
        rel = e[known] - (bias if np.isfinite(bias) else 0.0)
        row = {"t": t, "x": pw[0], "y": pw[1], "yaw": yaw, "known": known.mean(),
               "bias": bias, "abs_median": np.median(np.abs(rel)) if rel.size else np.nan,
               "abs_p95": np.percentile(np.abs(rel), 95) if rel.size else np.nan,
               "over_2cm": np.mean(np.abs(rel) > 0.02) if rel.size else np.nan,
               "odom_drift_xy": np.linalg.norm(p_wo[:2]), "odom_drift_yaw": r_wo.as_euler("xyz")[2]}
        if planar is not None:
            p = planar[k][roi]
            row["planar"] = np.nanmean(p) if np.isfinite(p).any() else np.nan
        rowsx.append(row)
        snapshots[k] = (wx, wy, wz, truth, error - (bias if np.isfinite(bias) else 0.0), ahead, side, pw, yaw)

    keys = list(rowsx[0].keys())
    table = {key: np.array([r[key] for r in rowsx], dtype=float) for key in keys}
    np.savetxt(out / "map_quality.csv", np.column_stack([table[k] for k in keys]), delimiter=",",
               header=",".join(keys), comments="")
    moving = np.r_[0.0, np.abs(np.diff(table["x"]))] > 1e-4
    summary = {"maps": int(len(rowsx)), "x_range": [float(table["x"].min()), float(table["x"].max())]}
    for key in ("known", "abs_median", "abs_p95", "over_2cm", "planar", "bias"):
        if key in table:
            v = table[key][moving & np.isfinite(table[key])]
            summary[key] = {"median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
                            "max": float(np.max(v))} if v.size else None
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))

    # 1. statistics along the course
    fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    x = table["x"]
    ax[0].plot(x, 100 * table["abs_median"], ".", ms=3, label="median |error|")
    ax[0].plot(x, 100 * table["abs_p95"], ".", ms=3, label="p95 |error|")
    ax[0].set_ylabel("tire tracks ahead\n[cm]")
    ax[0].legend(loc="upper left")
    ax[1].plot(x, 100 * table["bias"], ".", ms=3, color="C2")
    ax[1].set_ylabel("map offset under\nthe tires [cm]")
    ax[2].plot(x, table["known"], ".", ms=3, label="known")
    if "planar" in table:
        ax[2].plot(x, table["planar"], ".", ms=3, label="planar")
    ax[2].set_ylabel("fraction of\ntrack cells")
    ax[2].legend(loc="lower left")
    ax[2].set_ylim(0, 1.05)
    ax[3].plot(x, 100 * table["over_2cm"], ".", ms=3, color="C3")
    ax[3].set_ylabel("cells off by\n> 2 cm [%]")
    ax[3].set_xlabel("true base x [m]")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"Elevation map vs. true terrain, {AHEAD[0]}-{AHEAD[1]} m ahead on the tire tracks "
                 f"(relative to the ground under the tires)")
    fig.tight_layout()
    fig.savefig(out / "stats_along_course.png", dpi=130)
    plt.close(fig)

    # 2. snapshots and 3. track profiles
    keys_sorted = sorted(snapshots)
    xs_snap = np.array([snapshots[k][7][0] for k in keys_sorted])
    targets = args.at if args.at else list(np.linspace(xs_snap.min() + 0.5, xs_snap.max() - 0.2, 4))
    chosen = [keys_sorted[int(np.argmin(np.abs(xs_snap - target)))] for target in targets]
    fig, ax = plt.subplots(len(chosen), 4, figsize=(17, 3.3 * len(chosen)), squeeze=False)
    fig2, ax2 = plt.subplots(len(chosen), 2, figsize=(13, 2.8 * len(chosen)), squeeze=False)
    for r, k in enumerate(chosen):
        wx, wy, wz, truth, error, ahead, side, pw, yaw = snapshots[k]
        box = (np.abs(side) < 0.6) & (ahead > -0.4) & (ahead < 1.8)
        lo = np.nanpercentile(truth[box], 1) - 0.02
        hi = np.nanpercentile(truth[box], 99) + 0.04
        for c, (value, title, cmap, vmin, vmax) in enumerate([
                (wz, "map height [m]", "viridis", lo, hi), (truth, "true height [m]", "viridis", lo, hi),
                (error, "map - true, offset removed [m]", "RdBu_r", -0.04, 0.04),
                (planar[k] if planar is not None else labels[k], "planar (1) / not (0)", "coolwarm_r", 0, 1)]):
            m = np.where(box, value, np.nan)
            h = ax[r, c].scatter(wx[box], wy[box], c=m[box], s=2, cmap=cmap, vmin=vmin, vmax=vmax, marker="s")
            fig.colorbar(h, ax=ax[r, c], fraction=0.046)
            ax[r, c].set_aspect("equal")
            ax[r, c].set_title(f"{title}, base x = {pw[0]:.2f} m", fontsize=9)
            ax[r, c].plot(pw[0], pw[1], "k+", ms=10)
        for c, s in enumerate((TRACK, -TRACK)):
            line = (np.abs(side - s) < res) & (ahead > -0.3) & (ahead < 1.8)
            order = np.argsort(ahead[line])
            ax2[r, c].plot(ahead[line][order], truth[line][order], "k-", lw=1.5, label="true")
            ax2[r, c].plot(ahead[line][order], (truth + error)[line][order], ".", ms=3,
                           label="map (offset removed)")
            ax2[r, c].set_title(f"{'left' if s > 0 else 'right'} tire track, base x = {pw[0]:.2f} m", fontsize=9)
            ax2[r, c].set_xlabel("distance ahead of the base [m]")
            ax2[r, c].set_ylabel("height [m]")
            ax2[r, c].grid(alpha=0.3)
        ax2[r, 0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "snapshots.png", dpi=110)
    fig2.tight_layout()
    fig2.savefig(out / "track_profiles.png", dpi=120)
    plt.close("all")
    print(f"plots in {out}")


if __name__ == "__main__":
    main()
