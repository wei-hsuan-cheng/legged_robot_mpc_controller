#!/usr/bin/env python3
"""Offline check of the terrain gait supervisor's track scan on recorded or replayed maps, against the true terrain.

Mirrors TerrainGaitSupervisor::scanTrack (src/mpc/common/reference_manager/TerrainGaitSupervisor.cpp) in Python and
runs it on each map along the estimated tire tracks; the same scan on the scene's true heights (no plane labels:
every jump counts) gives the reference. Plots the largest jump ahead of the tires, the stepping decision with the
supervisor's hysteresis, and where they disagree. Within one plane only the part of a jump its fitted slope does not
explain counts (the planes are fitted here as PerceivedTerrain::fitRegionNormals does). merged_step_fraction is the
segmentation's share of sensed steps (raw jumps of at least the edge height) that lie inside one plane.

  python terrain_gait_offline.py <run dir> --maps replay.npz [--edge 0.025 --release 0.02 --speed 0.25]
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import terrain_map_quality as quality

TRACK = 0.227


def cell_lookup(entry, xy):
    """Height and label of the map cells at xy (n x 2), NaN height where unknown."""
    elevation, labels, center, res = entry
    rows, cols = elevation.shape
    ox = center[0] + (rows - 1) / 2 * res
    oy = center[1] + (cols - 1) / 2 * res
    i = np.floor((ox - xy[:, 0]) / res + 0.5).astype(int)
    j = np.floor((oy - xy[:, 1]) / res + 0.5).astype(int)
    inside = (i >= 0) & (j >= 0) & (i < rows) & (j < cols)
    h = np.full(len(xy), np.nan)
    lab = np.zeros(len(xy), dtype=int)
    h[inside] = elevation[i[inside], j[inside]]
    if labels is not None:
        lv = labels[i[inside], j[inside]]
        lab[inside] = np.where(np.isfinite(lv) & (lv > 0), lv, 0).astype(int)
    return h, lab


def fit_normals(elevation, labels, center, res):
    """Upward unit normal per plane label, as PerceivedTerrain::fitRegionNormals (>= 6 cells, normal z > 0.8)."""
    normals = {}
    if labels is None:
        return normals
    rows, cols = elevation.shape
    ox = center[0] + (rows - 1) / 2 * res
    oy = center[1] + (cols - 1) / 2 * res
    ii, jj = np.meshgrid(np.arange(rows), np.arange(cols), indexing="ij")
    ok = np.isfinite(elevation) & np.isfinite(labels) & (labels >= 1)
    for label in np.unique(labels[ok]).astype(int):
        sel = ok & (labels == label)
        if np.count_nonzero(sel) < 6:
            continue
        points = np.column_stack([ox - ii[sel] * res, oy - jj[sel] * res, elevation[sel]])
        centered = points - points.mean(axis=0)
        _, values, vectors = np.linalg.svd(centered, full_matrices=False)
        normal = vectors[-1] * (1 if vectors[-1][2] >= 0 else -1)
        if normal[2] > 0.8:
            normals[label] = normal
    return normals


def scan_track(lookup, start_xy, direction, start, end, step, args, normals=None, merged=None):
    lateral = np.array([-direction[1], direction[0]])
    best_h, best_s, unknown, unknown_s = 0.0, 0.0, False, end
    s = np.arange(start, end + 1e-9, step)
    for offset in (-args.half_width, 0.0, args.half_width):
        xy = start_xy + s[:, None] * direction + offset * lateral
        h, lab = lookup(xy)
        ok = np.isfinite(h)
        ks, kh, kl = s[ok], h[ok], lab[ok]
        previous = start - step
        for value in list(ks) + [end + step]:
            if value - previous > args.max_gap + (step if value > end else 0.0):
                unknown, unknown_s = True, min(unknown_s, previous + step)
            previous = value
        j = 0
        for i in range(len(ks)):
            j = max(j, i + 1)
            while j < len(ks) and ks[j] < ks[i] + args.baseline - 1e-9:
                j += 1
            if j >= len(ks):
                break
            if ks[j] - ks[i] > args.max_gap:
                continue
            rise = 0.0
            same = kl[i] > 0 and kl[i] == kl[j]
            if same and normals and kl[i] in normals:
                n = normals[kl[i]]
                d = (ks[j] - ks[i]) * direction
                rise = -(n[0] * d[0] + n[1] * d[1]) / n[2]
            if merged is not None and kl[i] > 0 and kl[j] > 0 and abs(kh[j] - kh[i]) >= args.edge:
                merged.append(same)
            jump = abs(kh[j] - kh[i] - rise)
            if jump > best_h:
                best_h, best_s = jump, ks[i]
    return best_h, best_s, unknown, unknown_s


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--maps", default="maps.npz")
    parser.add_argument("--csv", default="run.csv")
    parser.add_argument("--terrain", type=Path,
                        default=quality.ROOT / "description/mujoco/terrains/pineapple_gauntlet.xml")
    parser.add_argument("--edge", type=float, default=0.025)
    parser.add_argument("--release", type=float, default=0.02)
    parser.add_argument("--baseline", type=float, default=0.08)
    parser.add_argument("--max-gap", type=float, default=0.12)
    parser.add_argument("--look-ahead", type=float, default=0.2)
    parser.add_argument("--look-ahead-time", type=float, default=1.0)
    parser.add_argument("--look-behind", type=float, default=0.1)
    parser.add_argument("--half-width", type=float, default=0.03)
    parser.add_argument("--dwell", type=float, default=1.0)
    parser.add_argument("--speed", type=float, default=0.25, help="Commanded forward speed [m/s]")
    parser.add_argument("--no-labels", action="store_true", help="Ignore plane labels (every jump counts)")
    parser.add_argument("--out", default="gait_offline")
    args = parser.parse_args()
    out = args.run / args.out
    out.mkdir(exist_ok=True)

    maps = np.load(args.run / args.maps)
    stamps, centers, res = maps["stamps"], maps["centers"], float(maps["resolution"])
    elevation = maps["elevation"]
    labels = None if args.no_labels or "segmentation" not in maps else maps["segmentation"]
    est = maps["estimated_pose"]
    est_t, est_p, est_r = est[:, 0], est[:, 1:4], Rotation.from_quat(est[:, 4:8])
    gt = np.genfromtxt(args.run / args.csv, delimiter=",", names=True, dtype=None, encoding=None)
    gt_t = gt["time"].astype(float)
    gt_p = np.column_stack([gt["x"], gt["y"], gt["z"]]).astype(float)
    gt_yaw = gt["yaw"].astype(float)
    raster = quality.true_heights(args.terrain.resolve(), (gt_p[:, 0].min() - 1.0, gt_p[:, 0].max() + 3.0),
                                  (gt_p[:, 1].min() - 1.5, gt_p[:, 1].max() + 1.5))
    end = args.look_ahead + args.speed * args.look_ahead_time
    rows = []
    merged = []
    stepping, since = False, -1e9
    for k, t in enumerate(stamps):
        if t < est_t[0] or t > min(est_t[-1], gt_t[-1]):
            continue
        e = int(np.clip(np.searchsorted(est_t, t), 0, len(est_t) - 1))
        g = int(np.clip(np.searchsorted(gt_t, t), 0, len(gt_t) - 1))
        yaw = est_r[e].as_euler("xyz")[2]
        heading = np.array([np.cos(yaw), np.sin(yaw)])
        left = np.array([-heading[1], heading[0]])
        entry = (elevation[k], None if labels is None else labels[k], centers[k], res)
        normals = fit_normals(*entry)
        map_edge = max((scan_track(lambda xy: cell_lookup(entry, xy), est_p[e, :2] + side * TRACK * left, heading,
                                   -args.look_behind, end, res, args, normals, merged) for side in (1, -1)),
                       key=lambda r: r[0])
        gyaw = gt_yaw[g]
        gheading = np.array([np.cos(gyaw), np.sin(gyaw)])
        gleft = np.array([-gheading[1], gheading[0]])
        true_lookup = lambda xy: (quality.lookup(raster, xy[:, 0], xy[:, 1]), np.zeros(len(xy), dtype=int))
        true_edge = max((scan_track(true_lookup, gt_p[g, :2] + side * TRACK * gleft, gheading, -args.look_behind,
                                    end, 0.02, args) for side in (1, -1)), key=lambda r: r[0])
        threshold = args.release if stepping else args.edge
        wants = map_edge[0] >= threshold or map_edge[2]
        if stepping and wants:
            since = t  # the dwell counts from the last request
        if wants != stepping and not (stepping and t - since < args.dwell):
            stepping, since = wants, t
        true_wants = true_edge[0] >= args.edge
        rows.append([t, gt_p[g, 0], map_edge[0], map_edge[1], float(map_edge[2]), true_edge[0], true_edge[1],
                     float(stepping), float(true_wants)])
    r = np.array(rows)
    x = r[:, 1]
    moving = np.r_[0, np.abs(np.diff(x))] > 1e-4
    agree = np.mean((r[:, 2] >= args.edge) == (r[:, 5] >= args.edge))
    missed = np.mean((r[:, 5] >= args.edge) & (r[:, 7] < 0.5))
    extra = np.mean((r[:, 5] < args.edge) & (r[:, 7] > 0.5))
    summary = {"maps": len(r), "edge_threshold": args.edge, "jump_agreement": float(agree),
               "stepping_fraction": float(r[:, 7].mean()), "true_edge_fraction": float(r[:, 8].mean()),
               "missed_true_edge_fraction": float(missed), "stepping_without_true_edge_fraction": float(extra),
               "unknown_fraction": float(r[:, 4].mean()),
               "merged_step_fraction": float(np.mean(merged)) if merged else None,
               "sensed_steps": len(merged),
               "jump_error_cm": {"median": float(100 * np.median(np.abs(r[:, 2] - r[:, 5]))),
                                 "p95": float(100 * np.percentile(np.abs(r[:, 2] - r[:, 5]), 95))}}
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    np.savetxt(out / "gait_offline.csv", r, delimiter=",", comments="",
               header="t,x,map_jump,map_jump_at,map_unknown,true_jump,true_jump_at,stepping,true_wants")
    print(json.dumps(summary, indent=2))

    fig, ax = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True)
    ax[0].plot(x, 100 * r[:, 5], "k-", lw=1.2, label="true terrain")
    ax[0].plot(x, 100 * r[:, 2], ".", ms=3, color="C0", label="sensed map")
    ax[0].axhline(100 * args.edge, color="C3", ls="--", lw=1, label=f"edge {100 * args.edge:.1f} cm")
    ax[0].axhline(100 * args.release, color="C1", ls=":", lw=1, label=f"release {100 * args.release:.1f} cm")
    ax[0].set_ylabel("largest jump on the tire\ntracks ahead [cm]")
    ax[0].legend(loc="upper left", fontsize=8)
    ax[0].grid(alpha=0.3)
    ax[1].fill_between(x, 0, r[:, 8], step="post", color="0.8", label="true terrain asks for stepping")
    ax[1].plot(x, r[:, 7], "-", color="C2", lw=1.5, drawstyle="steps-post", label="supervisor: stepping")
    ax[1].scatter(x[r[:, 4] > 0.5], 0.5 * np.ones(np.sum(r[:, 4] > 0.5)), s=6, color="C3", label="unknown ahead")
    ax[1].set_yticks([0, 1], ["rolling", "stepping"])
    ax[1].set_xlabel("true base x [m]")
    ax[1].legend(loc="upper left", fontsize=8)
    ax[1].grid(alpha=0.3)
    fig.suptitle(f"Track scan {args.look_behind:.2f} m behind to {end:.2f} m ahead of the tires, "
                 f"{'without' if labels is None else 'with'} plane labels")
    fig.tight_layout()
    fig.savefig(out / "gait_offline.png", dpi=130)
    print(f"plot: {out / 'gait_offline.png'}")


if __name__ == "__main__":
    main()
