#!/usr/bin/env python3
"""Estimator runs against Gazebo's ground truth and against Nav2's plans: a figure and a summary.

Reads <bag><convert.out_suffix>/ (sim_bag_to_gt) and compare.runs: TUM files of the IMU's pose on
the bag's clock (simulation time), e.g. OpenVINS's <results_prefix>_openvins.txt. A run file that
doesn't exist yet is skipped with a warning, so the ground truth against the plan works alone.

For each run:
  - alignment to the ground truth: first_pose (its first pose put on the ground truth's IMU pose
    at that time) or se3 (the best rigid fit of the positions)
  - ATE: RMS position error after it, of base_link (as for the plan) and of the IMU (as
    vio_humble's recorder reports it); the SE(3)-best ATE and the Sim(3) scale too
  - final error, and drift = final error / ground-truth path length over the run
  - distance to Nav2's plan: base_link (x, y) to the plan in force (the latest one published
    before that moment), from the first plan on: RMS, mean, max
The ground truth's own distance to the plan is how closely the drone followed it. PX4's estimate
(compare.px4) is px4_base_world.txt: already in the world through map_to_world, not aligned again,
so its ATE is PX4's own error.

    ros2 run px4_offboard_tests sim_vio_compare --config sim_eval.yaml

Writes <bag>_gt/<out_name>.png and <out_name>_summary.yaml, then shows the figure (compare.show).
--config: a bare file name is looked up in this package's config folder; a path is used as given.
"""

import argparse
import os
import sys

import numpy as np
import yaml

from px4_offboard_tests.sim_eval_common import (Config, bag_path, fit_rigid, gt_dir, interpolate, inverse,
                                                pose, read_tum, resolve_config)

# Plot style (the user's): ground truth solid black and thicker, under the estimates; estimates
# thin, in run order yellow, blue, red, pink, brown.
COLOURS = ['#E6B800', '#1F5FD6', '#D62728', '#E377C2', '#8C564B']
PLAN_COLOUR = '#2CA02C'


def log(msg):
    print(msg, flush=True)


def load_plans(path):
    """[(t_sim, (M, 2) xy in world)] in time order."""
    if not os.path.isfile(path):
        return []
    rows = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    if rows.size == 0:
        return []
    plans = []
    for i in np.unique(rows[:, 0]):
        r = rows[rows[:, 0] == i]
        if len(r):
            plans.append((float(r[0, 1]), r[:, 4:6]))
    return sorted(plans, key=lambda p: p[0])


def load_goals(path):
    if not os.path.isfile(path):
        return np.zeros((0, 7))
    with open(path, encoding='utf-8') as f:
        if len(f.read().strip().splitlines()) < 2:  # header only: no RViz goals (e.g. a mission flight)
            return np.zeros((0, 7))
    rows = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    return rows if rows.size else np.zeros((0, 7))


def to_polyline(points, poly):
    """Distance of each (N, 2) point to the (M, 2) polyline."""
    if len(poly) == 1:
        return np.linalg.norm(points - poly[0], axis=1)
    a, b = poly[:-1], poly[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    ap = points[:, None, :] - a[None, :, :]
    u = np.clip((ap * ab[None]).sum(axis=2) / L2[None], 0, 1)
    closest = a[None] + u[..., None] * ab[None]
    return np.linalg.norm(points[:, None, :] - closest, axis=2).min(axis=1)


def plan_distance(t, xy, plans):
    """Distances to the plan in force at each time (NaN before the first plan)."""
    d = np.full(len(t), np.nan)
    if not plans:
        return d
    starts = np.array([p[0] for p in plans])
    which = np.searchsorted(starts, t, side='right') - 1
    for k, (_, poly) in enumerate(plans):
        sel = which == k
        if sel.any():
            d[sel] = to_polyline(xy[sel], poly)
    return d


def stats(d):
    d = d[np.isfinite(d)]
    if len(d) == 0:
        return None
    return {'rms': round(float(np.sqrt((d ** 2).mean())), 4), 'mean': round(float(d.mean()), 4),
            'max': round(float(d.max()), 4), 'samples': int(len(d))}


def path_length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def run_file(cfg, bag, value):
    path = os.path.expanduser(str(value).replace('{bag}', os.path.basename(bag)))
    return path if os.path.isabs(path) else os.path.join(os.path.dirname(bag), path)


def evaluate_run(label, stamps, imu_T, gt, T_imu_base, align, max_gap, plans):
    gt_t, gt_imu, gt_base = gt
    ok, gt_at = interpolate(gt_t, gt_imu, stamps, max_gap)
    if ok.sum() < 2:
        log(f'WARNING: {label}: no poses overlap the ground truth (clocks?): skipped')
        return None
    t, run, ref = stamps[ok], imu_T[ok], gt_at[ok]
    if align == 'first_pose':
        A = ref[0] @ inverse(run[0])
    elif align == 'se3':
        R, tr, _ = fit_rigid(run[:, :3, 3], ref[:, :3, 3])
        A = pose(tr, (0, 0, 0, 1))
        A[:3, :3] = R
    else:
        raise SystemExit(f'compare.align must be first_pose or se3, got {align!r}')
    run_w = A @ run
    base_w = run_w @ T_imu_base
    _, gt_base_at = interpolate(gt_t, gt_base, t, max_gap)
    err_base = np.linalg.norm(base_w[:, :3, 3] - gt_base_at[:, :3, 3], axis=1)
    err_imu = np.linalg.norm(run_w[:, :3, 3] - ref[:, :3, 3], axis=1)
    R, tr, _ = fit_rigid(run[:, :3, 3], ref[:, :3, 3])
    se3 = np.linalg.norm(run[:, :3, 3] @ R.T + tr - ref[:, :3, 3], axis=1)
    _, _, scale = fit_rigid(run[:, :3, 3], ref[:, :3, 3], scale=True)
    length = path_length(ref[:, :3, 3])
    return {
        'label': label, 't': t, 'xy': base_w[:, :2, 3], 'err': err_base,
        'summary': {
            'label': label, 'poses_matched': int(len(t)), 'poses_skipped': int((~ok).sum()),
            'span_s': [round(float(t[0]), 3), round(float(t[-1]), 3)], 'align': align,
            'ate_m': round(float(np.sqrt((err_base ** 2).mean())), 4),
            'ate_imu_m': round(float(np.sqrt((err_imu ** 2).mean())), 4),
            'ate_se3_best_m': round(float(np.sqrt((se3 ** 2).mean())), 4),
            'sim3_scale': round(scale, 4),
            'max_error_m': round(float(err_base.max()), 4),
            'final_error_m': round(float(err_base[-1]), 4),
            'gt_path_length_m': round(length, 3),
            'drift_percent': round(100 * float(err_base[-1]) / length, 3) if length > 0 else None,
            'plan_distance_m': stats(plan_distance(t, base_w[:, :2, 3], plans)),
        },
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Estimator runs vs ground truth and Nav2 plans.')
    parser.add_argument('--config', required=True, help='sim_eval config (bag, compare section)')
    args = parser.parse_args(argv)
    cfg = Config(resolve_config(args.config))
    bag = bag_path(cfg)
    folder = gt_dir(cfg)
    report_path = os.path.join(folder, 'report.yaml')
    if not os.path.isfile(report_path):
        raise SystemExit(f'{folder}: no report.yaml: run sim_bag_to_gt first')
    with open(report_path, encoding='utf-8') as f:
        report = yaml.safe_load(f)
    q = report['T_base_imu']
    T_base_imu = pose(q['xyz'], q['q_xyzw'])
    T_imu_base = inverse(T_base_imu)
    max_gap = cfg.number('compare.max_match_gap_s')
    align = str(cfg.get('compare.align'))

    gt_t, gt_imu = read_tum(os.path.join(folder, 'gt_imu.txt'))
    _, gt_base = read_tum(os.path.join(folder, 'gt_base.txt'))
    plans = load_plans(os.path.join(folder, 'plans.csv'))
    goals = load_goals(os.path.join(folder, 'goals.csv'))
    gt_plan = stats(plan_distance(gt_t, gt_base[:, :2, 3], plans))

    lines, summaries = [], []
    runs = cfg.get('compare.runs')
    if not isinstance(runs, list):
        raise SystemExit(f'{cfg.path}: "compare.runs" must be a list (use [] for none)')
    for run in runs:
        if not isinstance(run, dict) or 'label' not in run or 'file' not in run:
            raise SystemExit(f'{cfg.path}: each compare.runs entry needs label and file, got {run!r}')
        path = run_file(cfg, bag, run['file'])
        if not os.path.isfile(path):
            log(f'WARNING: {run["label"]}: {path} not found: skipped')
            continue
        stamps, poses = read_tum(path)
        r = evaluate_run(str(run['label']), stamps, poses, (gt_t, gt_imu, gt_base), T_imu_base,
                         align, max_gap, plans)
        if r:
            r['summary']['file'] = path
            lines.append(r)
    if cfg.flag('compare.px4'):
        pt, pT = read_tum(os.path.join(folder, 'px4_base_world.txt'))
        ok, gb = interpolate(gt_t, gt_base, pt, max_gap)
        err = np.linalg.norm(pT[ok, :3, 3] - gb[ok, :3, 3], axis=1)
        length = path_length(gb[ok, :3, 3])
        lines.append({'label': 'PX4 estimate', 't': pt[ok], 'xy': pT[ok, :2, 3], 'err': err, 'summary': {
            'label': 'PX4 estimate', 'poses_matched': int(ok.sum()), 'align': 'map_to_world (not re-aligned)',
            'ate_m': round(float(np.sqrt((err ** 2).mean())), 4), 'max_error_m': round(float(err.max()), 4),
            'final_error_m': round(float(err[-1]), 4), 'gt_path_length_m': round(length, 3),
            'plan_distance_m': stats(plan_distance(pt[ok], pT[ok, :2, 3], plans))}})
    if len(lines) > len(COLOURS):
        raise SystemExit(f'{len(lines)} lines, colours for {len(COLOURS)}')

    summary = {'bag': bag, 'ground_truth': {'poses': int(len(gt_t)),
                                             'path_length_m': round(path_length(gt_base[:, :3, 3]), 3),
                                             'plan_distance_m': gt_plan},
               'plans': len(plans), 'map_to_world': report.get('map_to_world'),
               'runs': [r['summary'] for r in lines]}
    name = str(cfg.get('compare.out_name'))
    with open(os.path.join(folder, f'{name}_summary.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(summary, f, sort_keys=False, default_flow_style=None)

    log(f'{"":24s} {"ATE m":>8s} {"final m":>8s} {"drift %":>8s} {"plan rms m":>11s} {"plan max m":>11s}')
    if gt_plan:
        log(f'{"ground truth":24s} {"":>8s} {"":>8s} {"":>8s} {gt_plan["rms"]:11.3f} {gt_plan["max"]:11.3f}')
    for r in lines:
        s = r['summary']
        p = s.get('plan_distance_m') or {}
        log(f'{s["label"]:24s} {s["ate_m"]:8.3f} {s["final_error_m"]:8.3f} '
            f'{(s.get("drift_percent") or float("nan")):8.2f} {p.get("rms", float("nan")):11.3f} '
            f'{p.get("max", float("nan")):11.3f}')

    import matplotlib
    if not cfg.flag('compare.show'):
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(13, 7.2), gridspec_kw={'width_ratios': [2.3, 1]})
    for k, (_, poly) in enumerate(plans):
        ax.plot(poly[:, 0], poly[:, 1], color=PLAN_COLOUR, lw=1.4, ls='--', zorder=2,
                label=(('Nav2 plan' + (f' (ground truth to it: {gt_plan["rms"]:.2f} m rms)' if gt_plan else ''))
                       if k == 0 else None))
    if len(goals):
        ax.plot(goals[:, 4], goals[:, 5], 'x', color=PLAN_COLOUR, ms=9, mew=2, zorder=3, label='goals')
    ax.plot(gt_base[:, 0, 3], gt_base[:, 1, 3], color='black', lw=2.2, zorder=1, label='ground truth')
    for c, r in zip(COLOURS, lines):
        s = r['summary']
        p = s.get('plan_distance_m')
        ax.plot(r['xy'][:, 0], r['xy'][:, 1], color=c, lw=0.9, zorder=4,
                label=f'{s["label"]}: ATE {s["ate_m"]:.3f} m' + (f', plan {p["rms"]:.2f} m rms' if p else ''))
    ax.plot(gt_base[0, 0, 3], gt_base[0, 1, 3], 'o', color='black', ms=6, zorder=5)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x east [m] (Gazebo world)')
    ax.set_ylabel('y north [m]')
    ax.set_title(f'{os.path.basename(bag)}: top view, base_link ({align} alignment)')
    ax.grid(alpha=0.3)
    fig.legend(*ax.get_legend_handles_labels(), loc='lower center', ncol=2, frameon=False)

    labels = [r['summary']['label'] for r in lines]
    x = np.arange(len(lines))
    ate = [r['summary']['ate_m'] for r in lines]
    plan_rms = [(r['summary'].get('plan_distance_m') or {}).get('rms', np.nan) for r in lines]
    bx.bar(x - 0.2, ate, 0.4, color=COLOURS[:len(lines)], label='ATE vs ground truth')
    bx.bar(x + 0.2, plan_rms, 0.4, color=COLOURS[:len(lines)], hatch='//', alpha=0.6,
           label='distance to plan (rms)')
    if gt_plan:
        bx.axhline(gt_plan['rms'], color='black', lw=1.2, ls=':', label='ground truth to plan (rms)')
    bx.set_xticks(x, labels, rotation=20, ha='right')
    bx.set_ylabel('m')
    bx.set_title('errors')
    bx.grid(axis='y', alpha=0.3)
    bx.legend(fontsize=8)
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    png = os.path.join(folder, f'{name}.png')
    fig.savefig(png, dpi=150)
    log(f'Wrote {png} and {name}_summary.yaml')
    if cfg.flag('compare.show'):
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
