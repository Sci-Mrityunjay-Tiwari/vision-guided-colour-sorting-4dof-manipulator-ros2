#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""analyze_results.py - turn pick_place_metrics.csv into summary tables and figures for the report.

Run:  ros2 run manipulator_controller analyze_results.py [csv] [--run RUN_ID]
Writes into <csv folder>/analysis/: summary.csv and PNG figures (success by object, failure stages,
localisation error, cycle-time breakdown).
"""
import argparse
import csv
import statistics as st
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def load(path, run):
    """READ CSV: all rows, or only one run_id."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if run in (None, r['run_id'])]
    for r in rows:
        r['success'] = r['success'] == 'True'
        for k in ('det_error_m', 'planning_time_s', 'motion_time_s', 'cycle_time_sim_s', 'path_length_rad'):
            r[k] = float(r[k]) if r.get(k) not in (None, '') else None
    return rows


def mean_sd(values):
    v = [x for x in values if x is not None]
    return (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0) if v else (float('nan'), float('nan'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='?', default=str(Path.home() / 'pick_place_results/pick_place_metrics.csv'))
    ap.add_argument('--run', default=None, help='analyse a single run_id only')
    a = ap.parse_args()
    rows = load(a.csv, a.run)
    if not rows:
        raise SystemExit('No rows found.')
    out = Path(a.csv).parent / 'analysis'
    out.mkdir(exist_ok=True)

    # SUMMARY TABLE: per object and overall (success rate, localisation error, timing).
    groups = defaultdict(list)
    for r in rows:
        groups[r['object']].append(r)
    groups['ALL'] = rows
    table = []
    for name, rs in groups.items():
        keys = ('det_error_m', 'planning_time_s', 'motion_time_s', 'cycle_time_sim_s')
        e, pt, mt, ct = (mean_sd(r[k] for r in rs) for k in keys)
        rate = round(100 * sum(r['success'] for r in rs) / len(rs), 1)
        table.append({'object': name, 'attempts': len(rs), 'success_rate_%': rate,
                      'loc_error_cm_mean': round(100 * e[0], 2), 'loc_error_cm_sd': round(100 * e[1], 2),
                      'planning_s_mean': round(pt[0], 3), 'motion_s_mean': round(mt[0], 2),
                      'cycle_s_mean': round(ct[0], 2), 'cycle_s_sd': round(ct[1], 2)})
    with open(out / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    for t in table:
        print(t)

    # FIGURE 1: success rate per object.
    objs = [t for t in table if t['object'] != 'ALL']
    plt.figure(figsize=(7, 3.5))
    plt.bar([t['object'] for t in objs], [t['success_rate_%'] for t in objs], color='#4C72B0')
    plt.ylabel('Success rate (%)'), plt.ylim(0, 105), plt.xticks(rotation=30, ha='right')
    plt.title('Pick-and-place success per object'), plt.tight_layout()
    plt.savefig(out / 'success_by_object.png', dpi=200)

    # FIGURE 2: where failures happen (pipeline stage).
    stages = Counter(r['failed_stage'] for r in rows if not r['success'])
    if stages:
        plt.figure(figsize=(6, 3.5))
        plt.bar(list(stages), list(stages.values()), color='#C44E52')
        plt.ylabel('Count'), plt.xticks(rotation=30, ha='right'), plt.title('Failure stages')
        plt.tight_layout(), plt.savefig(out / 'failure_stages.png', dpi=200)

    # FIGURE 3: camera localisation error distribution per object.
    plt.figure(figsize=(7, 3.5))
    data = [[100 * r['det_error_m'] for r in groups[t['object']] if r['det_error_m'] is not None] for t in objs]
    plt.boxplot([d or [float('nan')] for d in data])           # labels set below (works on old and new matplotlib)
    plt.xticks(range(1, len(objs) + 1), [t['object'] for t in objs], rotation=30, ha='right')
    plt.ylabel('Localisation error (cm)'), plt.title('Two-camera localisation')
    plt.tight_layout(), plt.savefig(out / 'localisation_error.png', dpi=200)

    # FIGURE 4: mean time budget per cycle (planning vs commanded motion vs other: gripper, settling, overhead).
    plt.figure(figsize=(7, 3.5))
    plan = [t['planning_s_mean'] for t in objs]
    motion = [t['motion_s_mean'] for t in objs]
    other = [max(t['cycle_s_mean'] - p - m, 0) for t, p, m in zip(objs, plan, motion)]
    names = [t['object'] for t in objs]
    plt.bar(names, plan, label='planning')
    plt.bar(names, motion, bottom=plan, label='motion')
    plt.bar(names, other, bottom=[p + m for p, m in zip(plan, motion)], label='gripper/settle/other')
    plt.ylabel('Time per cycle (s)'), plt.xticks(rotation=30, ha='right'), plt.legend(), plt.title('Cycle time')
    plt.tight_layout(), plt.savefig(out / 'cycle_time.png', dpi=200)
    print(f'Analysis written to {out}')


if __name__ == '__main__':
    main()
