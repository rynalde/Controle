#!/usr/bin/env python3
"""Turn one recorded run into CSV files, metrics.json and PNG plots.

  python3 scripts/analyze_run.py RUN_DIR [--limit 0.05]
RUN_DIR has bag/ (ros2 bag: /cfN/pose, /formation/targets), phases.json and optionally
gt/gt_cfN.csv (CrazySim ground truth). Metrics use ground truth when it exists, else the pose topics.
"""
import argparse
import json
import os
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402
from rosbags.typesys import get_typestore, Stores  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lcp_formation_core import convergence_time, formation_error, min_pairwise_distance  # noqa

STORES = {'humble': Stores.ROS2_HUMBLE, 'jazzy': Stores.ROS2_JAZZY}


def read_bag(bag):
    poses, tgt_t, tgt = {}, [], []
    store = get_typestore(STORES[os.environ.get('ROS_DISTRO', 'humble')])
    with AnyReader([bag], default_typestore=store) as reader:
        for conn, _, raw in reader.messages():
            msg = reader.deserialize(raw, conn.msgtype)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if conn.topic == '/formation/targets':
                tgt_t.append(t)
                tgt.append([[p.position.x, p.position.y, p.position.z] for p in msg.poses])
            else:
                p = msg.pose.position
                poses.setdefault(conn.topic.split('/')[1], []).append([t, p.x, p.y, p.z])
    return {k: np.array(v) for k, v in sorted(poses.items())}, np.array(tgt_t), np.array(tgt)


def interp(series, t):
    """series (M, 4) [t, x, y, z] -> positions at times t, (T, 3)."""
    return np.stack([np.interp(t, series[:, 0], series[:, i]) for i in (1, 2, 3)], axis=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--limit', type=float, default=0.05, help='convergence band [m]')
    ap.add_argument('--window', type=float, default=3.0, help='steady-state window [s]')
    a = ap.parse_args()
    d = a.run_dir

    est, tgt_t, tgt = read_bag(d / 'bag')
    phases = json.loads((d / 'phases.json').read_text())['phases']
    names = list(est)
    gt_files = [d / 'gt' / f'gt_{n}.csv' for n in names]
    gt = {n: np.loadtxt(f, delimiter=',', skiprows=1) for n, f in zip(names, gt_files) if f.exists()}
    src, src_name = (gt, 'ground_truth') if len(gt) == len(names) else (est, 'pose_topic')

    for n in names:
        np.savetxt(d / f'pose_{n}.csv', est[n], delimiter=',', header='t,x,y,z', comments='')
    np.savetxt(d / 'targets.csv', np.column_stack([tgt_t, tgt.reshape(len(tgt_t), -1)]), delimiter=',',
               header='t,' + ','.join(f'{n}_{c}' for n in names for c in 'xyz'), comments='')

    p_at = {k: np.stack([interp(s[n], tgt_t) for n in names], axis=1) for k, s in (('src', src), ('est', est))}
    err = formation_error(p_at['src'], tgt)
    err_est = formation_error(p_at['est'], tgt)

    def window(phase):
        t1 = phases[phase][1]
        return (tgt_t > t1 - a.window) & (tgt_t <= t1)

    form = (tgt_t >= phases['form'][0]) & (tgt_t <= phases['form'][1])
    t_all = np.arange(phases['takeoff'][0], phases['land'][1], 0.05)
    dmin = min_pairwise_distance(np.stack([interp(src[n], t_all) for n in names], axis=1))
    metrics = {
        'source': src_name,
        'law': json.loads((d / 'phases.json').read_text())['law'],
        'formation_error_m': float(max(err[window('form')].mean(), err[window('hold')].mean())),
        'formation_error_form_m': float(err[window('form')].mean()),
        'formation_error_hold_m': float(err[window('hold')].mean()),
        'formation_error_rotate_max_m': float(err[(tgt_t >= phases['rotate'][0]) & (tgt_t <= phases['rotate'][1])].max()),
        'formation_error_pose_topic_m': float(max(err_est[window('form')].mean(), err_est[window('hold')].mean())),
        'convergence_time_s': convergence_time(tgt_t[form], err[form], a.limit),
        'convergence_limit_m': a.limit,
        'min_distance_m': float(dmin.min()),
    }
    (d / 'metrics.json').write_text(json.dumps(metrics, indent=1))
    print(json.dumps(metrics, indent=1))

    t0 = phases['takeoff'][0]
    fig, ax = plt.subplots(figsize=(6, 6))
    for i, n in enumerate(names):
        s = src[n][(src[n][:, 0] >= t0) & (src[n][:, 0] <= phases['land'][0])]
        ax.plot(s[:, 1], s[:, 2], label=n)
        ax.plot(*tgt[0, i, :2], 'kx')
        ax.plot(*tgt[-1, i, :2], 'ko', mfc='none')
    ax.set(aspect='equal', xlabel='x [m]', ylabel='y [m]', title=f'XY ({src_name}); x start, o end target')
    ax.legend()
    fig.savefig(d / 'trajectories.png', dpi=120)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(tgt_t - t0, err * 100, label=f'formation error ({src_name})')
    ax1.plot(tgt_t - t0, err_est * 100, '--', label='formation error (pose topic)')
    ax1.axhline(a.limit * 100, color='r', ls=':')
    ax1.set(ylabel='[cm]')
    ax1.legend()
    ax2.plot(t_all - t0, dmin)
    ax2.axhline(0.3, color='r', ls=':')
    ax2.set(xlabel='t [s]', ylabel='min distance [m]')
    for ax in (ax1, ax2):
        for name, (b, e) in phases.items():
            ax.axvspan(b - t0, e - t0, alpha=0.08, color='C%d' % (list(phases).index(name) % 10))
    fig.savefig(d / 'error.png', dpi=120)


if __name__ == '__main__':
    main()
