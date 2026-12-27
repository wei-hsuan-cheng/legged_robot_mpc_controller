#!/usr/bin/env python3
"""Contact force IMM (legged_robot_state_estimator, docs/math/03_contact_force_imm.md) against MuJoCo's contact wrench.

Input (tests/wb_id_walk_test.py --record-contact-forces): <run>/run_contact_forces.csv, one row per controller tick
with the simulator's wheel contact sensors (world axes, force on the tire) and the estimator's exported contact force
of the same tick, and <run>/run.csv, the ground-truth base odometry (its yaw gives the heading frame).

Forces are compared in the heading frame: forward, lateral (left) and vertical. The ground-truth mode of a tire is
swing without contact (normal force under the sensor's 2 N threshold), stance when its force lies in the estimator's
stance cone (|f_xy| <= 0.8 f_z) and collision otherwise.

Usage (numpy and matplotlib): python3 tests/contact_force_report.py LABEL=RUN_DIR [LABEL=RUN_DIR ...]
[--out report.pdf] [--title TEXT] [--window START DURATION], each RUN_DIR a walk test's --prefix RUN_DIR/run.
Each run gets contact_force_stats.json and PNGs in its directory. The report starts with a table of all runs, then
shows each run's force components and mode probabilities, then the last run's whole-run view and error distributions.
"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

SIDES = ("left", "right")
SENSOR = {"left": "left_wheel_contact", "right": "right_wheel_contact"}
AXES = ("forward", "lateral", "vertical")
MU = 0.8  # the estimator's stanceFrictionCoefficient
MODES = ("swing", "stance", "collision")

# dataviz reference palette in fixed order: slot 1 blue (IMM estimate), slot 2 orange (quasi-static force);
# ground truth in the text ink.
GT_INK, INK, MUTED, GRID = "#1f1f1f", "#2b2b2b", "#6b6b6b", "#e6e6e6"
BLUE, ORANGE = "#257de0", "#f47230"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "mathtext.fontset": "cm", "font.size": 9, "axes.titlesize": 10,
    "axes.labelsize": 9, "axes.edgecolor": "#b0b0b0", "axes.labelcolor": INK, "xtick.color": MUTED,
    "ytick.color": MUTED, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "legend.fontsize": 8, "figure.dpi": 100,
})


def load(run):
    with (run / "run_contact_forces.csv").open() as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = np.array([[float(x) for x in r] for r in reader if len(r) == len(header)])
    col = {name: rows[:, i] for i, name in enumerate(header)}
    with (run / "run.csv").open() as f:
        reader = csv.DictReader(f)
        odom = [(float(r["time"]), float(r["yaw"])) for r in reader]
    odom = np.array(sorted(set(odom)))
    return col, odom


def heading_frame(world, yaw):
    """World-axis vectors (N x 3) into forward / lateral / vertical of the heading yaw."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * world[:, 0] + s * world[:, 1], -s * world[:, 0] + c * world[:, 1], world[:, 2]], axis=1)


def vec(col, prefix):
    return np.stack([col[prefix + ".x"], col[prefix + ".y"], col[prefix + ".z"]], axis=1)


def gt_mode(force, contact):
    horizontal = np.hypot(force[:, 0], force[:, 1])
    stance = (force[:, 2] > 0) & (horizontal <= MU * force[:, 2])
    return np.where(contact < 0.5, 0, np.where(stance, 1, 2))


def transitions(flag):
    d = np.diff(flag.astype(int))
    return np.flatnonzero(d == 1) + 1, np.flatnonzero(d == -1) + 1


def latency(t, truth, estimate, horizon=0.1):
    """Delay from each ground-truth touchdown (lift-off) until the estimate agrees [s]; nan if not within horizon."""
    out = {}
    for name, edges, target in (("touchdown", transitions(truth)[0], True), ("liftoff", transitions(truth)[1], False)):
        delays = []
        for i in edges:
            j = i
            while j < len(t) and t[j] - t[i] <= horizon and estimate[j] != target:
                j += 1
            delays.append(t[j] - t[i] if j < len(t) and t[j] - t[i] <= horizon else np.nan)
        out[name] = np.array(delays)
    return out


def rmse(e):
    return float(np.sqrt(np.mean(e ** 2))) if len(e) else float("nan")


def analyze(run, label, window):
    col, odom = load(run)
    t_all = col["time"]
    valid = (col["humanoid_linear_kf/valid"] > 0.5) & (col["humanoid_linear_kf/contact_force.valid"] > 0.5)
    t = t_all[valid] - t_all[valid][0]
    yaw = np.interp(t_all[valid], odom[:, 0], np.unwrap(odom[:, 1]))
    period = np.median(np.diff(t_all))

    data, stats = {}, {"samples": int(valid.sum()), "duration_s": float(t[-1]), "period_ms": 1e3 * float(period),
                       "rows": int(len(t_all))}
    for side in SIDES:
        sensor, est = SENSOR[side], f"humanoid_linear_kf/contact_force.{side}"
        gt = heading_frame(vec(col, sensor + "/force")[valid], yaw)
        imm = heading_frame(vec(col, est + ".force")[valid], yaw)
        pseudo = heading_frame(vec(col, est + ".pseudo_force")[valid], yaw)
        std = vec(col, est + ".force_std")[valid]
        prob = np.stack([col[f"{est}.probability.{m}"][valid] for m in MODES], axis=1)
        contact = col[sensor + "/contact"][valid] > 0.5
        mode = gt_mode(vec(col, sensor + "/force")[valid], col[sensor + "/contact"][valid])
        scheduled = col[f"humanoid_linear_kf/diagnostics.foot_stance.{side}"][valid] > 0.5
        est_contact = prob[:, 1] + prob[:, 2] > 0.5
        data[side] = dict(gt=gt, imm=imm, pseudo=pseudo, std=std, prob=prob, contact=contact, mode=mode,
                          scheduled=scheduled, est_contact=est_contact)

        s = {}
        for subset, mask in (("all", np.ones_like(contact)), ("gt_contact", contact), ("gt_air", ~contact)):
            s[subset] = {
                "fraction": float(mask.mean()),
                **{f"imm_rmse_{a}": rmse((imm - gt)[mask, i]) for i, a in enumerate(AXES)},
                **{f"pseudo_rmse_{a}": rmse((pseudo - gt)[mask, i]) for i, a in enumerate(AXES)},
                **{f"imm_bias_{a}": float(np.mean((imm - gt)[mask, i])) if mask.any() else float("nan")
                   for i, a in enumerate(AXES)},
                **{f"gt_mean_{a}": float(np.mean(gt[mask, i])) if mask.any() else float("nan")
                   for i, a in enumerate(AXES)},
                **{f"imm_median_abs_{a}": float(np.median(np.abs(imm - gt)[mask, i])) if mask.any() else float("nan")
                   for i, a in enumerate(AXES)},
                **{f"imm_p95_abs_{a}": float(np.percentile(np.abs(imm - gt)[mask, i], 95)) if mask.any()
                   else float("nan") for i, a in enumerate(AXES)},
                **{f"pseudo_median_abs_{a}": float(np.median(np.abs(pseudo - gt)[mask, i])) if mask.any()
                   else float("nan") for i, a in enumerate(AXES)},
            }
        tp = np.sum(est_contact & contact)
        s["contact_detection"] = {
            "accuracy": float(np.mean(est_contact == contact)),
            "recall_contact": float(tp / max(contact.sum(), 1)),
            "recall_air": float(np.sum(~est_contact & ~contact) / max((~contact).sum(), 1)),
            "precision_contact": float(tp / max(est_contact.sum(), 1)),
            "scheduled_accuracy": float(np.mean(scheduled == contact)),
        }
        lat = latency(t, contact, est_contact)
        s["latency_ms"] = {k: {"events": int(len(v)), "matched": int(np.isfinite(v).sum()),
                               "median": 1e3 * float(np.nanmedian(v)) if np.isfinite(v).any() else None,
                               "p90": 1e3 * float(np.nanpercentile(v, 90)) if np.isfinite(v).any() else None}
                           for k, v in lat.items()}
        confusion = np.zeros((3, 3), int)
        np.add.at(confusion, (mode, prob.argmax(axis=1)), 1)
        s["mode_confusion_rows_gt_cols_est"] = confusion.tolist()
        s["nis_mean"] = float(np.mean(col[f"{est}.nis"][valid]))
        s["force_std_mean"] = std.mean(axis=0).tolist()
        stats[side] = s
    (run / "contact_force_stats.json").write_text(json.dumps(stats, indent=2) + "\n")

    # Zoom window: the middle 3 s unless given.
    if window:
        w0, w1 = window[0], window[0] + window[1]
    else:
        w0 = 0.5 * t[-1] - 1.5
        w1 = w0 + 3.0
    zoom = (t >= w0) & (t <= w1)

    figures = []

    # 1. Vertical force over the whole run.
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True, constrained_layout=True)
    for ax, side in zip(axes, SIDES):
        d = data[side]
        ax.plot(t, d["gt"][:, 2], color=GT_INK, lw=0.9, label="MuJoCo contact force")
        ax.plot(t, d["imm"][:, 2], color=BLUE, lw=0.9, label="IMM estimate")
        ax.set_ylabel(f"{side} wheel $f_z$ [N]")
        ax.axvspan(w0, w1, color="#d8d8d8", alpha=0.35, lw=0)
    axes[0].legend(loc="upper right", ncol=2)
    axes[0].set_title(f"{label}: vertical contact force over the run (shaded: the zoom window)", loc="left")
    axes[-1].set_xlabel("time since the estimate became valid [s]")
    figures.append(("overview", fig))

    # 2. Force components in the zoom window.
    fig, axes = plt.subplots(3, 2, figsize=(11, 7.2), sharex=True, constrained_layout=True)
    for c, side in enumerate(SIDES):
        d = data[side]
        for r, axis in enumerate(AXES):
            ax = axes[r, c]
            ax.fill_between(t[zoom], d["imm"][zoom, r] - 2 * d["std"][zoom, r], d["imm"][zoom, r] + 2 * d["std"][zoom, r],
                            color=BLUE, alpha=0.15, lw=0, label=r"IMM $\pm 2\sigma$")
            ax.plot(t[zoom], d["pseudo"][zoom, r], color=ORANGE, lw=0.8, label="quasi-static force")
            ax.plot(t[zoom], d["gt"][zoom, r], color=GT_INK, lw=1.0, label="MuJoCo")
            ax.plot(t[zoom], d["imm"][zoom, r], color=BLUE, lw=1.0, label="IMM estimate")
            ax.set_ylabel(f"{axis} [N]")
            if r == 0:
                ax.set_title(f"{side} wheel", loc="left")
        axes[-1, c].set_xlabel("time [s]")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    order = [labels.index(n) for n in ("MuJoCo", "IMM estimate", r"IMM $\pm 2\sigma$", "quasi-static force")]
    fig.legend([handles[i] for i in order], [labels[i] for i in order], loc="outside upper right", ncol=4)
    fig.suptitle(f"{label}: contact force in the heading frame", x=0.01, ha="left")
    figures.append(("components", fig))

    # 3. Mode probabilities against the ground-truth contact.
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True, constrained_layout=True)
    for ax, side in zip(axes, SIDES):
        d = data[side]
        ax.fill_between(t[zoom], 0, d["contact"][zoom].astype(float), step="post", color="#d8d8d8", lw=0,
                        label="MuJoCo contact")
        ax.step(t[zoom], d["scheduled"][zoom].astype(float) * 1.04, where="post", color=MUTED, lw=0.8, ls="--",
                label="scheduled stance")
        ax.plot(t[zoom], d["prob"][zoom, 1] + d["prob"][zoom, 2], color=BLUE, lw=1.1, label="P(stance) + P(collision)")
        ax.plot(t[zoom], d["prob"][zoom, 2], color=ORANGE, lw=1.1, label="P(collision)")
        ax.set_ylim(-0.05, 1.12)
        ax.set_ylabel(f"{side} wheel")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="outside upper right", ncol=4)
    axes[0].set_title(f"{label}: mode probabilities", loc="left")
    axes[-1].set_xlabel("time [s]")
    figures.append(("modes", fig))

    # 4. Error distribution in contact, per axis (IMM and quasi-static force).
    fig, axes = plt.subplots(2, 3, figsize=(11, 5.4), constrained_layout=True)
    for r, side in enumerate(SIDES):
        d = data[side]
        m = d["contact"]
        for c, axis in enumerate(AXES):
            ax = axes[r, c]
            e_imm, e_ps = (d["imm"] - d["gt"])[m, c], (d["pseudo"] - d["gt"])[m, c]
            lim = np.nanpercentile(np.abs(np.concatenate([e_imm, e_ps])), 99) if m.any() else 1.0
            bins = np.linspace(-lim, lim, 61)
            ax.hist(e_ps, bins=bins, color=ORANGE, alpha=0.55, label="quasi-static force")
            ax.hist(e_imm, bins=bins, color=BLUE, alpha=0.55, label="IMM estimate")
            ax.set_xlabel(f"{axis} error [N]")
            if c == 0:
                ax.set_ylabel(f"{side} wheel, ticks")
    axes[0, 0].legend(loc="upper left")
    fig.suptitle(f"{label}: force error while MuJoCo reports contact", x=0.01, ha="left")
    figures.append(("errors", fig))
    for name, fig in figures:
        fig.savefig(run / f"contact_force_{name}.png", dpi=150)
    return stats, dict(figures)


def summary_rows(stats):
    """Both wheels pooled by averaging (the two sides are mirror images of one gait)."""
    def both(get):
        return 0.5 * (get(stats["left"]) + get(stats["right"]))
    rows = []
    for axis in AXES:
        rows.append((f"{axis} RMSE in contact [N]", both(lambda s: s["gt_contact"][f"imm_rmse_{axis}"])))
    for axis in AXES:
        rows.append((f"{axis} median |error| in contact [N]", both(lambda s: s["gt_contact"][f"imm_median_abs_{axis}"])))
    rows.append(("vertical RMSE in the air [N]", both(lambda s: s["gt_air"]["imm_rmse_vertical"])))
    rows.append(("contact recognized in contact [%]", 100 * both(lambda s: s["contact_detection"]["recall_contact"])))
    rows.append(("air recognized in the air [%]", 100 * both(lambda s: s["contact_detection"]["recall_air"])))
    rows.append(("contact flag right, per tick [%]", 100 * both(lambda s: s["contact_detection"]["accuracy"])))
    rows.append(("gait schedule right, per tick [%]", 100 * both(lambda s: s["contact_detection"]["scheduled_accuracy"])))

    def liftoff(key):
        return lambda s: s["latency_ms"]["liftoff"][key] if s["latency_ms"]["liftoff"][key] is not None else np.nan
    rows.append(("lift-off delay, median [ms]", both(liftoff("median"))))
    rows.append(("lift-off delay, p90 [ms]", both(liftoff("p90"))))

    def collision_rate(s):
        c = np.array(s["mode_confusion_rows_gt_cols_est"])
        return c[1, 2] / max(c[1].sum(), 1)
    rows.append(("stance called collision [%]", 100 * both(collision_rate)))
    rows.append(("mean NIS (7 dims)", both(lambda s: s["nis_mean"])))
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+", metavar="LABEL=RUN_DIR")
    parser.add_argument("--out", type=Path, help="Report PDF (default: <last run>/../contact_force_imm.pdf)")
    parser.add_argument("--window", type=float, nargs=2, metavar=("START", "DURATION"),
                        help="Zoom window, seconds from the first valid sample (default: the middle 3 s)")
    parser.add_argument("--title", default="Contact force IMM against MuJoCo's contact wrench")
    args = parser.parse_args()
    runs = [(entry.split("=", 1)[0], Path(entry.split("=", 1)[1])) for entry in args.runs]
    out = args.out or runs[-1][1].parent / "contact_force_imm.pdf"
    results = [(label, *analyze(run, label, args.window)) for label, run in runs]

    names = [r[0] for r in summary_rows(results[0][1])]
    table = [[name] + [f"{summary_rows(stats)[i][1]:.1f}" for _, stats, _ in results] for i, name in enumerate(names)]
    fig, ax = plt.subplots(figsize=(11, 0.75 + 0.3 * (len(table) + 1)), constrained_layout=True)
    ax.axis("off")
    first = 0.34
    t = ax.table(cellText=table, colLabels=["mean of the two wheels"] + [r[0] for r in results],
                 colWidths=[first] + [(1 - first) / len(results)] * len(results), bbox=[0, 0, 1, 1],
                 cellLoc="right", colLoc="right")
    t.auto_set_font_size(False)
    t.set_fontsize(9)
    for (row, column), cell in t.get_celld().items():
        cell.set_edgecolor(GRID)
        if column == 0:
            cell.set_text_props(ha="left")
            cell._loc = "left"
        if row == 0:
            cell.set_text_props(color=INK, weight="bold")
    ax.set_title(args.title, loc="left")
    with PdfPages(out) as pdf:
        pdf.savefig(fig)
        fig.savefig(out.with_suffix(".summary.png"), dpi=150)
        plt.close(fig)
        for index, (label, stats, figures) in enumerate(results):
            pages = ["components", "modes"] + (["overview", "errors"] if index == len(results) - 1 else [])
            for name in pages:
                pdf.savefig(figures[name])
        for _, _, figures in results:
            for fig in figures.values():
                plt.close(fig)
    for label, stats, _ in results:
        print(label, json.dumps({name: round(value, 2) for name, value in summary_rows(stats)}))
    print(out)


if __name__ == "__main__":
    main()
