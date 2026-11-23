#!/usr/bin/env python3
"""Lighthouse static accuracy: Crazyflie placed by hand on reference points you measured.

  python3 scripts/lh_static_accuracy.py radio://0/80/2M/E7E7E7E701 points.csv [--seconds 5] [--out out/accuracy.csv]
points.csv: one point per line "name,x,y,z" in metres (Lighthouse frame). For each point the script
asks you to place the Crazyflie, records the estimate, and prints the error. No takeoff.
"""
import argparse
import csv

import cflib.crtp
import numpy as np

from lh_precision import record


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('uri')
    ap.add_argument('points')
    ap.add_argument('--seconds', type=float, default=5.0)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    with open(a.points) as f:
        points = [(r[0], np.array(r[1:4], float)) for r in csv.reader(f) if r and not r[0].startswith('#')]
    cflib.crtp.init_drivers()
    rows = []
    for name, ref in points:
        input(f'Place the Crazyflie on "{name}" {ref} and press Enter...')
        est = record(a.uri, a.seconds)[:, 1:].mean(axis=0)
        e = est - ref
        rows.append([name, *ref, *est, *e, np.linalg.norm(e)])
        print(f'{name}: estimate {np.round(est, 4)}  error {np.round(e * 100, 1)} cm  |e| {np.linalg.norm(e) * 100:.1f} cm')
    errs = np.array([r[-1] for r in rows])
    print(f'mean |e| {errs.mean() * 100:.1f} cm   max |e| {errs.max() * 100:.1f} cm   ({len(rows)} points)')
    if a.out:
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['name', 'ref_x', 'ref_y', 'ref_z', 'est_x', 'est_y', 'est_z', 'ex', 'ey', 'ez', 'e_norm'])
            w.writerows(rows)


if __name__ == '__main__':
    main()
