#!/usr/bin/env python3
"""Lighthouse precision: Crazyflie at rest, log stateEstimate.x/y/z, print mean and standard deviation.

  python3 scripts/lh_precision.py radio://0/80/2M/E7E7E7E701 [--seconds 30] [--csv out/precision.csv]
Logging only. No takeoff, no motor commands.
"""
import argparse
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger
import numpy as np

VARS = ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z']


def record(uri, seconds, period_ms=10):
    """Return an (M, 4) array [t, x, y, z] logged from the Crazyflie for `seconds`."""
    lg = LogConfig(name='lh', period_in_ms=period_ms)
    for v in VARS:
        lg.add_variable(v, 'float')
    rows = []
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf, SyncLogger(scf, lg) as logger:
        t_end = time.time() + seconds
        for ts, data, _ in logger:
            rows.append([ts / 1000.0] + [data[v] for v in VARS])
            if time.time() > t_end:
                break
    return np.array(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('uri')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    cflib.crtp.init_drivers()
    print(f'Recording {a.seconds:.0f} s. Do not move the Crazyflie.')
    d = record(a.uri, a.seconds)
    if a.csv:
        np.savetxt(a.csv, d, delimiter=',', header='t,x,y,z', comments='')
    mean, std = d[:, 1:].mean(axis=0), d[:, 1:].std(axis=0, ddof=1)
    print(f'samples: {len(d)}')
    for i, axis in enumerate('xyz'):
        print(f'{axis}: mean {mean[i]:+.4f} m   std {std[i] * 1000:.2f} mm')


if __name__ == '__main__':
    main()
