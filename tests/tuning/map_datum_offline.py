#!/usr/bin/env python3
"""Map-vs-proprioception datum of each stance tire over a recorded perception run.

The MPC ties the map's relative heights to proprioception: per stance tire, datum = its proprioceptive ground (tire
centre height less the radius, in odom) minus the map's tire-contact height under it. With an aligned map the datum
only carries map noise; when odometry slips horizontally (a tire spinning against a riser) the map slides under the
tires and the datum jumps by up to the step height. This replays that computation on the recorded visualization maps
(extract_terrain_maps.py) and the logged estimate, against the odom slip measured with ground truth.

  python3 map_datum_offline.py <run dir> [--maps maps.npz] [--zoom T0 T1]

Writes <run>/gait_report/map_datum.png and prints the datum statistics.
"""

import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait_switch_report as report  # noqa: E402

RADIUS = 0.0925
FEET = ("left", "right")


def lookup(maps, k, x, y):
    """Height of map k at odom (x, y); nan outside the map or unknown."""
    res = float(maps["resolution"])
    cx, cy = maps["centers"][k]
    lx, ly = maps["length"]
    rows, cols = maps["elevation"].shape[1:]
    r = int(np.floor((cx + 0.5 * lx - x) / res))
    c = int(np.floor((cy + 0.5 * ly - y) / res))
    if not (0 <= r < rows and 0 <= c < cols):
        return np.nan
    return float(maps["elevation"][k, r, c])


def tire_contact(maps, k, x, y, heading):
    """PerceivedTerrain::tireContactHeight: where the tire's circle first meets the map along the heading."""
    res = float(maps["resolution"])
    best = np.nan
    for s in np.arange(-RADIUS, RADIUS + 1e-9, res):
        h = lookup(maps, k, x + s * heading[0], y + s * heading[1])
        if np.isfinite(h):
            v = h - (RADIUS - np.sqrt(max(RADIUS ** 2 - s ** 2, 0.0)))
            best = v if not np.isfinite(best) else max(best, v)
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--maps", type=Path, help="default: <run>/maps.npz")
    parser.add_argument("--zoom", type=float, nargs=2, metavar=("T0", "T1"))
    parser.add_argument("--step", type=float, default=0.05, help="sample period [s]")
    args = parser.parse_args()
    with np.load(args.maps or args.run / "maps.npz") as archive:  # once: an NpzFile decompresses on every access
        maps = {name: archive[name] for name in archive.files}
    gt, _ = report.read_csv(args.run / "run.csv")
    tr, _ = report.read_csv(args.run / "run_tracking.csv")
    t = tr["t"]
    keep = np.isfinite(tr["obs_base/x"])
    samples = np.arange(max(t[keep][0], maps["stamps"][0]) + 1.0, t[keep][-1], args.step)
    rows = []
    for ts in samples:
        i = min(np.searchsorted(t, ts), t.size - 1)
        k = np.searchsorted(maps["stamps"], t[i], side="right") - 1
        if k < 0:
            continue
        mode = tr["plan_mode"][i]
        yaw = tr["obs_base/yaw"][i]
        heading = (np.cos(yaw), np.sin(yaw))
        g = min(np.searchsorted(gt["time"], t[i]), gt["time"].size - 1)
        slip = tr["obs_base/x"][i] - gt["x"][g]  # estimate minus truth along the course
        datum = []
        for foot, stance in (("left", mode in (2, 3)), ("right", mode in (1, 3))):
            if not stance:
                datum.append(np.nan)
                continue
            x, y, z = (tr[f"obs_foot/{foot}_tire_center/{a}"][i] for a in "xyz")
            datum.append(z - RADIUS - tire_contact(maps, k, x, y, heading))
        rows.append([t[i], gt["x"][g], slip, *datum, t[i] - maps["stamps"][k]])
    a = np.array(rows)
    tt, xs, slip, dl, dr, age = a.T
    # slip rate: odometry moving against the truth, over 0.5 s
    rate = np.full_like(slip, np.nan)
    n = max(1, int(round(0.5 / args.step)))
    rate[n:] = (slip[n:] - slip[:-n]) / (tt[n:] - tt[:-n])
    both = np.column_stack([dl, dr])
    calm = np.abs(rate) < 0.05
    slipping = np.abs(rate) >= 0.1
    for name, sel in (("all", np.ones_like(calm)), ("odom calm (|slip rate| < 0.05 m/s)", calm),
                      ("odom slipping (|slip rate| >= 0.1 m/s)", slipping)):
        v = np.abs(both[sel][np.isfinite(both[sel])])
        if v.size:
            print(f"{name}: n={v.size} |datum| median {np.median(v):.4f} p95 {np.percentile(v, 95):.4f} "
                  f"p99 {np.percentile(v, 99):.4f} max {v.max():.4f} m")
    spread = np.abs(dl - dr)
    v = spread[np.isfinite(spread) & calm]
    if v.size:
        print(f"double stance, odom calm: |left - right datum| median {np.median(v):.4f} p95 "
              f"{np.percentile(v, 95):.4f} p99 {np.percentile(v, 99):.4f} m")
    for threshold in (0.02, 0.025, 0.03):
        hit = (np.abs(both) > threshold).any(axis=1)
        print(f"|datum| > {threshold}: {hit[calm].mean():.3f} of calm samples, {hit[slipping].mean():.3f} "
              f"of slipping samples")

    out = args.run / "gait_report"
    out.mkdir(exist_ok=True)
    fig, ax = plt.subplots(3, 1, figsize=(13, 8), sharex=True)
    sel = np.ones_like(tt, dtype=bool) if not args.zoom else (tt >= args.zoom[0]) & (tt <= args.zoom[1])
    ax[0].plot(tt[sel], slip[sel] - slip[sel][0], lw=1, label="odom x minus true x (from the window start)")
    ax[0].plot(tt[sel], rate[sel], lw=1, label="slip rate over 0.5 s [m/s]")
    ax[0].set_ylabel("odometry [m, m/s]")
    ax[0].legend(loc="upper left", fontsize=8)
    for d, label in ((dl, "left"), (dr, "right")):
        ax[1].plot(tt[sel], d[sel], ".", ms=2, label=f"{label} stance tire")
    ax[1].axhline(0.025, color="0.5", lw=0.8, ls="--")
    ax[1].axhline(-0.025, color="0.5", lw=0.8, ls="--")
    ax[1].set_ylabel("datum: ground - map [m]")
    ax[1].legend(loc="upper left", fontsize=8)
    ax[2].plot(tt[sel], xs[sel], lw=1, color="0.3")
    ax[2].set_ylabel("true base x [m]")
    ax[2].set_xlabel("t [s]")
    for axis in ax:
        axis.grid(alpha=0.3)
    fig.tight_layout()
    name = "map_datum.png" if not args.zoom else f"map_datum_{args.zoom[0]:g}_{args.zoom[1]:g}.png"
    fig.savefig(out / name, dpi=110)
    print(out / name)


if __name__ == "__main__":
    main()
