#!/usr/bin/env python3
"""Several VIO runs' trajectories in one figure, each aligned to the ground truth and labelled with its ATE.

  plot_compare.py --run-dir <run folder> [<run folder> ...] [--config compare_plot_live.yaml] [--output <png>] [--dry-run]
  plot_compare.py --config config/compare_plot_carla3.yaml [--dry-run]

No ROS needed (numpy, matplotlib, PyYAML): runs in the vio_humble container or on the host. Every setting is in the
YAML; nothing has a default here.
--run-dir: a live run's folder (live_<date>_<time>_<setup>/, Gazebo or CARLA-Air alike), or several from the same
flight (one estimator each). The ground truth is the first folder's gt.txt; every other TUM file in the folders is a
run (openvins.txt, supervins.txt, letvins.txt ...; not gt.txt, *timing*.txt or *_summary.txt). The settings, the
labels and colours per estimator (by file name) and the output and title templates come from --config, by default
config/compare_plot_live.yaml next to this script. The run folders are root's on the host (the container wrote
them): run it in the container, or give --output a path of yours.
--config alone: the files are named in the YAML (folder, ground_truth, runs), as in config/compare_plot_carla3.yaml.
Per run: its poses are matched with the ground-truth pose nearest in time (within max_dt), the SE(3) (or Sim(3), align)
transform that fits them best (Umeyama, as evo_ape -a and record_poses.py) is applied to its whole trajectory, and
the ATE is the RMSE of the position errors after it. The ground truth is drawn over the time all runs cover.
align anchor (anchor_yaw): no fit; each run is put on the ground truth at its first pose inside the ground truth's
time span, the full pose (only position and yaw), as the live plot and record_poses.py do, so all start at the same
pose and the error is the drift from there ("from start": its RMSE; also in the table, with the error at the end).
A ground truth that starts late (the launches' gt_start, after a warm-up) sets that start. The ATE (SE(3), Sim(3))
is the same in every mode; in the bars, the hatched one is then the error from the start instead of Sim(3). Each run
is drawn only over the ground truth's time span.
Each run gets its own colour (yellow, blue, red, pink, brown, ...; per run in the YAML too), thin; the
ground truth is thick, solid black (under the runs).
--dry-run: checks the files and prints the ATE table, writes nothing.
show (YAML) true: after saving, the figure opens in a window (zoom, pan); the script ends when it is closed. Needs a
display (in the container: DISPLAY and xhost +si:localuser:root on the host); without one it only saves.
"""
import argparse
import os
import sys

import numpy as np
import yaml

NAME = "plot_compare"
KEYS = {"output": str, "title": str, "align": str, "max_dt": float, "panels": list, "ate_bars": str, "dpi": int,
        "show": bool}
FILE_KEYS = {"folder": str, "ground_truth": str, "runs": list}  # --config alone: the files named in the YAML
DIR_KEYS = {"estimators": dict}                                    # --run-dir: the files found in the folders
LIVE_CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "config",
                           "compare_plot_live.yaml")
NOT_RUNS = ("gt.txt",)  # with *timing*.txt and *_summary.txt: the other text files of a live run's folder
PANELS = ("top", "side", "height", "ate")
# yellow, blue, red, pink, brown, then more; the runs thin, the ground truth thick black
COLORS = ["#E6B800", "#1F5FD6", "#D62728", "#E377C2", "#8C564B", "#17BECF", "#2CA02C", "#7F7F7F"]
DASHES = ["-"]
GT_STYLE = {"color": "black", "linestyle": "-", "lw": 2.2}
RUN_LW = 0.9


def fail(msg):
    sys.exit("%s: %s" % (NAME, msg))


def load_config(path, from_dirs):
    if not os.path.isfile(path):
        fail("%s: no such config" % path)
    with open(path) as f:
        cfg = yaml.safe_load(f)
    for k, kind in dict(KEYS, **(DIR_KEYS if from_dirs else FILE_KEYS)).items():
        if k not in cfg:
            fail("%s: no %s" % (path, k))
        if kind is float and isinstance(cfg[k], int):
            cfg[k] = float(cfg[k])
        if not isinstance(cfg[k], kind):
            fail("%s: %s must be a %s" % (path, k, kind.__name__))
    if cfg["align"] not in ("se3", "sim3", "anchor", "anchor_yaw"):
        fail("align %s: se3, sim3, anchor or anchor_yaw" % cfg["align"])
    if cfg["ate_bars"] not in ("se3", "both"):
        fail("ate_bars %s: se3 (SE(3) only) or both (also Sim(3), or from start with align anchor)" % cfg["ate_bars"])
    bad = [p for p in cfg["panels"] if p not in PANELS]
    if bad or not cfg["panels"]:
        fail("panels %s: some of %s" % (cfg["panels"], ", ".join(PANELS)))
    if from_dirs:
        for name, e in cfg["estimators"].items():
            if not isinstance(e, dict) or "label" not in e or "color" not in e:
                fail("%s: estimators.%s needs label and color" % (path, name))
        return cfg
    if not cfg["runs"]:
        fail("no runs")
    for i, r in enumerate(cfg["runs"]):
        if not isinstance(r, dict) or "label" not in r or "trajectory" not in r:
            fail("run %d: needs label and trajectory" % (i + 1))
    return cfg


def is_tum(path):
    """True if the first data line of `path` has TUM's 8 numbers"""
    with open(path) as f:
        for line in f:
            if line.strip() and not line.lstrip().startswith("#"):
                try:
                    return len([float(v) for v in line.split()]) == 8
                except ValueError:
                    return False
    return False


def from_run_dirs(cfg, dirs, output):
    """Fills folder, ground_truth, runs, output and title of cfg from live run folders: the ground truth is the first
    folder's gt.txt, the runs every other TUM file in them (labels and colours from estimators, by file name)"""
    dirs = [os.path.abspath(os.path.expanduser(d.rstrip("/"))) for d in dirs]
    for d in dirs:
        if not os.path.isdir(d):
            fail("%s: no such folder" % d)
    if not os.path.isfile(os.path.join(dirs[0], "gt.txt")):
        fail("%s: no gt.txt (the live launch writes it with gt:=; the ground truth comes from the first folder)" % dirs[0])
    runs, used = [], set()
    for d in dirs:
        for name in sorted(os.listdir(d)):
            stem, ext = os.path.splitext(name)
            if ext != ".txt" or name in NOT_RUNS or "timing" in stem or stem.endswith("_summary"):
                continue
            if not is_tum(os.path.join(d, name)):
                print("%s: %s isn't a TUM file (t x y z qx qy qz qw): left out" % (NAME, os.path.join(d, name)))
                continue
            e = cfg["estimators"].get(stem, {"label": stem, "color": COLORS[len(runs) % len(COLORS)]})
            label = e["label"] + (" (%s)" % os.path.basename(d) if len(dirs) > 1 and e["label"] in used else "")
            used.add(e["label"])
            runs.append({"label": label, "trajectory": os.path.join(d, name), "color": e["color"]})
    if not runs:
        fail("no estimator file (TUM .txt besides gt.txt) in %s" % ", ".join(dirs))
    names = {"run": os.path.basename(dirs[0]), "run_dir": dirs[0]}
    cfg.update(folder=dirs[0], ground_truth="gt.txt", runs=runs,
               output=output or cfg["output"].format(**names), title=cfg["title"].format(**names))
    print("%s: ground truth %s; runs: %s" % (NAME, os.path.join(dirs[0], "gt.txt"),
                                             ", ".join("%s (%s)" % (r["label"], r["trajectory"]) for r in runs)))
    return cfg


def resolve(cfg, p):
    return os.path.join(os.path.expanduser(cfg["folder"]), os.path.expanduser(p))


def load_tum(path):
    if not os.path.isfile(path):
        fail("%s: no such file (has the run been made? on the host, folder is ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/...)" % path)
    rows = np.loadtxt(path, comments="#", ndmin=2)
    if rows.shape[1] != 8 or not len(rows):
        fail("%s: not a TUM file (t x y z qx qy qz qw)" % path)
    return rows[np.argsort(rows[:, 0], kind="stable")]


def quat_matrix(q):
    """Rotation matrices of quaternions (rows x y z w)"""
    q = np.atleast_2d(q) / np.linalg.norm(np.atleast_2d(q), axis=1)[:, None]
    x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def anchor(est, gt, yaw_only):
    """(est's positions put on the ground truth at its first pose inside it, stats): position interpolated, the
    rotation the full one (or about z only), as vio_ros.align_first_pose; errors against the interpolated ground truth"""
    inside = (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])
    if inside.sum() < 2:
        return None, None
    first = est[inside][0]
    g = gt[np.argmin(np.abs(gt[:, 0] - first[0]))]
    R = quat_matrix(g[4:8])[0] @ quat_matrix(first[4:8])[0].T
    yaw = np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])
    if yaw_only:
        R = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
    p0 = np.array([np.interp(first[0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)])
    p = (est[:, 1:4] - first[1:4]) @ R.T + p0
    e = inside & (est[:, 0] >= first[0])
    err = np.linalg.norm(p[e] - np.array([np.interp(est[e, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)]).T, axis=1)
    return p, {"rmse": np.sqrt((err ** 2).mean()), "final": err[-1], "t0": first[0]}


def align(est, gt, max_dt, with_scale):
    """(est's positions mapped onto the ground truth, stats) with the transform fitted on the matched poses"""
    i = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    j = np.where(np.abs(gt[i - 1, 0] - est[:, 0]) <= np.abs(gt[i, 0] - est[:, 0]), i - 1, i)
    ok = np.abs(gt[j, 0] - est[:, 0]) <= max_dt
    if ok.sum() < 3:
        return None, None
    a, b = est[ok, 1:4], gt[j[ok], 1:4]
    ma, mb = a.mean(axis=0), b.mean(axis=0)
    U, S, Vt = np.linalg.svd((b - mb).T @ (a - ma))
    d = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ d @ Vt
    scale = np.trace(np.diag(S) @ d) / ((a - ma) ** 2).sum()
    err = np.linalg.norm((a - ma) @ R.T + mb - b, axis=1)
    err_sim3 = np.linalg.norm(scale * (a - ma) @ R.T + mb - b, axis=1)
    s = scale if with_scale else 1.0
    p = s * (est[:, 1:4] - ma) @ R.T + mb
    t = est[ok, 0]
    return p, {"n": int(ok.sum()), "of": len(est), "t0": t[0], "t1": t[-1], "rmse": np.sqrt((err ** 2).mean()),
               "max": err.max(), "sim3_rmse": np.sqrt((err_sim3 ** 2).mean()), "scale": scale}


def legend(r, se3_only):
    s = r["stats"]
    # ATE RMSE and the largest position error, both after the SE(3) fit (user, 2026-12-07: max error in the legend)
    if se3_only:
        return "%s  (ATE %.3f m, max %.3f m)" % (r["label"], s["rmse"], s["max"])
    if r["anchor"]:
        return "%s  (ATE %.3f m, max %.3f m, from start %.3f m)" % (r["label"], s["rmse"], s["max"], s["anchored"])
    return "%s  (ATE %.3f m, max %.3f m, Sim3 %.3f m)" % (r["label"], s["rmse"], s["max"], s["sim3_rmse"])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run-dir", nargs="+", metavar="FOLDER",
                    help="live run folder(s): gt.txt and the estimators' files are taken from them")
    ap.add_argument("--config", help="the settings; with --run-dir by default " + LIVE_CONFIG)
    ap.add_argument("--output", help="with --run-dir: the figure's path instead of the config's output template")
    ap.add_argument("--dry-run", action="store_true", help="check the files and print the ATEs, write nothing")
    a = ap.parse_args()
    if a.run_dir:
        cfg = from_run_dirs(load_config(os.path.expanduser(a.config or LIVE_CONFIG), True), a.run_dir, a.output)
    elif a.config:
        if a.output:
            ap.error("--output only with --run-dir (the config names the output)")
        cfg = load_config(a.config, False)
    else:
        ap.error("give --run-dir (a live run's folder) or --config")

    gt = load_tum(resolve(cfg, cfg["ground_truth"]))
    runs = []
    for k, r in enumerate(cfg["runs"]):
        est = load_tum(resolve(cfg, r["trajectory"]))
        p, st = align(est, gt, cfg["max_dt"], cfg["align"] == "sim3")
        if st is None:
            fail("%s: fewer than 3 poses within %g s of a ground-truth pose (clocks?)" % (r["trajectory"], cfg["max_dt"]))
        p_an, an = anchor(est, gt, cfg["align"] == "anchor_yaw")
        st.update(anchored=an["rmse"], anchored_final=an["final"])
        if cfg["align"].startswith("anchor"):
            p = p_an
        keep = (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])  # drawn over the ground truth's span only
        est, p = est[keep], p[keep]
        runs.append(dict(r, t=est[:, 0], p=p, stats=st, anchor=cfg["align"].startswith("anchor"), color=r.get("color", COLORS[k % len(COLORS)]),
                         linestyle=r.get("linestyle", DASHES[k % len(DASHES)])))

    lines = ["# %s, drawn %s, matched within %g s; ATE: position RMSE after the SE(3) fit (Sim(3): with scale); "
             "anchored: RMSE and end error with the run put on the ground truth at its first pose in it (%s), no fit"
             % (resolve(cfg, cfg["ground_truth"]), cfg["align"], cfg["max_dt"],
                "yaw only" if cfg["align"] == "anchor_yaw" else "full pose"),
             "%-36s %10s %10s %10s %10s %12s %10s %14s %8s" % ("# run", "ATE_SE3_m", "max_m", "ATE_Sim3_m", "scale",
                                                               "anchored_m", "end_m", "matched/poses", "span_s")]
    for r in runs:
        s = r["stats"]
        lines.append("%-36s %10.3f %10.3f %10.3f %10.4f %12.3f %10.3f %14s %8.1f" % (
            '"%s"' % r["label"], s["rmse"], s["max"], s["sim3_rmse"], s["scale"], s["anchored"], s["anchored_final"],
            "%d/%d" % (s["n"], s["of"]), s["t1"] - s["t0"]))
    print("\n".join(lines))
    if a.dry_run:
        print("%s: dry run, would write %s and its .txt" % (NAME, resolve(cfg, cfg["output"])))
        return

    import matplotlib
    show = cfg["show"] and bool(os.environ.get("DISPLAY"))
    if cfg["show"] and not show:
        print("%s: no DISPLAY, the figure is only saved" % NAME)
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = min(r["stats"]["t0"] for r in runs)
    t1 = max(r["stats"]["t1"] for r in runs)
    g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
    panels = cfg["panels"]
    widths = [2.2 if p in ("top", "side") else 1.6 for p in panels]
    fig, axes = plt.subplots(1, len(panels), figsize=(sum(widths) * 3.2, 6.2),
                             gridspec_kw={"width_ratios": widths}, squeeze=False)
    handles = None
    for ax, panel in zip(axes[0], panels):
        if panel in ("top", "side"):
            i, j = (0, 1) if panel == "top" else (0, 2)
            ax.plot(g[:, 1 + i], g[:, 1 + j], label="ground truth", zorder=1, **GT_STYLE)
            ax.plot(g[0, 1 + i], g[0, 1 + j], "k*", ms=12, zorder=5)
            for r in runs:
                ax.plot(r["p"][:, i], r["p"][:, j], color=r["color"], linestyle=r["linestyle"], lw=RUN_LW, zorder=3,
                        label=legend(r, cfg["ate_bars"] == "se3"))
            ax.set_xlabel("x [m]")
            ax.set_ylabel("y [m]" if panel == "top" else "z [m]")
            ax.set_aspect("equal", adjustable="datalim")
            ax.set_title("top view (x-y)" if panel == "top" else "side view (x-z)", fontsize=10)
            ax.grid(True, alpha=0.4)
            handles = ax.get_legend_handles_labels()
        elif panel == "height":
            ax.plot(g[:, 0] - t0, g[:, 3], label="ground truth", zorder=1, **GT_STYLE)
            for r in runs:
                ax.plot(r["t"] - t0, r["p"][:, 2], color=r["color"], linestyle=r["linestyle"], lw=RUN_LW,
                        label="%s  (ATE %.3f m)" % (r["label"], r["stats"]["rmse"]))
            ax.set_xlabel("time [s]")
            ax.set_ylabel("z [m]")
            ax.set_title("height", fontsize=10)
            ax.grid(True, alpha=0.4)
            handles = handles or ax.get_legend_handles_labels()
        else:  # ate bars: SE3 solid, Sim3 hatched, per run
            y = np.arange(len(runs))
            se3 = [r["stats"]["rmse"] for r in runs]
            anchored = runs[0]["anchor"]  # anchor modes: the hatched bar is the error from the common start, no fit
            if cfg["ate_bars"] == "se3":  # one bar per run
                sim3 = []
                ax.barh(y, se3, 0.6, color=[r["color"] for r in runs], edgecolor="black", label="SE(3)")
                for k in range(len(runs)):
                    ax.text(se3[k], y[k], " %.3f" % se3[k], va="center", fontsize=8)
            else:
                sim3 = [r["stats"]["anchored" if anchored else "sim3_rmse"] for r in runs]
                ax.barh(y - 0.2, se3, 0.38, color=[r["color"] for r in runs], edgecolor="black", label="SE(3)")
                ax.barh(y + 0.2, sim3, 0.38, color=[r["color"] for r in runs], edgecolor="black", hatch="//",
                        alpha=0.6, label="from start" if anchored else "Sim(3)")
                for k in range(len(runs)):
                    ax.text(se3[k], y[k] - 0.2, " %.3f" % se3[k], va="center", fontsize=8)
                    ax.text(sim3[k], y[k] + 0.2, " %.3f" % sim3[k], va="center", fontsize=8)
            ax.set_yticks(y)
            ax.set_yticklabels([r["label"] for r in runs], fontsize=8)
            ax.invert_yaxis()
            ax.set_xlim(0, max(se3 + sim3) * 1.3)
            ax.set_xlabel("ATE RMSE [m]")
            ax.set_title("ATE, SE(3)-aligned" if cfg["ate_bars"] == "se3" else
                         "ATE (solid: SE(3), hatched: %s)" % ("from start, no fit" if anchored else "Sim(3)"), fontsize=10)
            ax.grid(True, axis="x", alpha=0.4)
    if handles:
        fig.legend(*handles, loc="lower center", ncol=min(2, len(handles[0])), fontsize=9, frameon=False)
    fig.suptitle(cfg["title"], fontsize=12)
    rows = (len(runs) + 1 + 1) // 2
    fig.tight_layout(rect=(0, 0.045 * rows + 0.02, 1, 0.96))
    out = resolve(cfg, cfg["output"])
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    if not os.access(os.path.dirname(os.path.abspath(out)), os.W_OK):
        fail("can't write %s (the run folders are root's on the host): run it in the container, or give --output "
             "a path of yours" % out)
    fig.savefig(out, dpi=cfg["dpi"])
    table = os.path.splitext(out)[0] + ".txt"
    with open(table, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("%s: wrote %s and %s" % (NAME, out, table))
    if show:
        print("%s: showing the figure; close its window to end" % NAME)
        plt.show()


if __name__ == "__main__":
    main()
