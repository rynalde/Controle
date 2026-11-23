#!/usr/bin/env python3
"""Lighthouse position, in safe steps: base-station status, geometry and drone position.

Read-only: this script never writes to the Crazyflie, never arms it, never spins motors and
never sends setpoints. The base stations cannot be connected to directly - the Lighthouse deck
just receives their sweeps - so everything is read from the Crazyflie.

  python3 tools/lh_position.py radio://0/80/2M/E7E7E7E701
  python3 tools/lh_position.py radio://0/80/2M/E7E7E7E701 --seconds 20 --csv out/lh.csv
  python3 tools/lh_position.py radio://0/80/2M/E7E7E7E701 --reset-estimator

Safety:
  * Propellers OFF and the Crazyflie still on the floor for the first run.
  * Close cfclient first: only one program can use the Crazyradio.
  * --reset-estimator only resets the position estimator (no motors). Use it only while the
    Crazyflie is still: a reset while moving makes the position jump.
"""
import argparse
import csv
import sys
import threading
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.mem import LighthouseMemHelper, MemoryElement
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger

POS_VARS = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z')
RAW_LH_VARS = ('lighthouse.x', 'lighthouse.y', 'lighthouse.z')
LH_RATE_VARS = ('lighthouse.posRt', 'lighthouse.estBs0Rt', 'lighthouse.estBs1Rt')
LH_VARS = (
    'lighthouse.status',
    'lighthouse.bsAvailable',
    'lighthouse.bsReceive',
    'lighthouse.bsActive',
    'lighthouse.bsGeoVal',
    'lighthouse.bsCalVal',
)
STATUS_TEXT = {
    0: 'not receiving sweeps',
    1: 'no geometry/calibration',
    2: 'LH ready',
}
STABLE_SPREAD_M = 0.02     # 2 cm max spread between samples to call the position stable
GEOMETRY_TIMEOUT_S = 10.0


def has_var(cf, name):
    """True if the connected Crazyflie exposes this log variable."""
    toc = (cf.log.toc.toc if cf.log.toc else {})
    group, param = name.split('.', 1)
    return group in toc and param in toc[group]


def mask_to_ids(mask):
    """Bitmask -> '1, 2' (base station numbers as shown in cfclient, 1-based)."""
    if mask is None:
        return 'unknown'
    ids = [str(i + 1) for i in range(16) if mask & (1 << i)]
    return ', '.join(ids) if ids else 'none'


def read_lh_status(scf, seconds=1.5):
    """Step 2: log the lighthouse status bitmasks for a moment. Returns the last sample."""
    available = [v for v in LH_VARS if has_var(scf.cf, v)]
    if 'lighthouse.status' not in available:
        print('  Lighthouse deck not detected (no lighthouse.status variable).')
        print('  Check that the deck is mounted and the firmware is up to date.')
        return None

    lg = LogConfig('lh_status', period_in_ms=100)
    for var in available:
        lg.add_variable(var)

    latest = {}
    with SyncLogger(scf, lg) as logger:
        t_end = time.monotonic() + seconds
        for _ts, data, _name in logger:
            latest.update(data)
            if time.monotonic() >= t_end:
                break

    status = latest.get('lighthouse.status')
    print(f'  LH status     : {status} ({STATUS_TEXT.get(status, "unknown")})')
    try:
        system_type = scf.cf.param.get_value('lighthouse.systemType')
    except Exception:
        system_type = None
    if system_type is not None:
        label = {'1': 'V1', '2': 'V2'}.get(str(system_type).strip(), str(system_type))
        print(f'  LH system type: {label} (lighthouse.systemType={system_type})')
    for var, label in (
        ('lighthouse.bsAvailable', 'available'),
        ('lighthouse.bsReceive', 'receiving'),
        ('lighthouse.bsActive', 'active'),
        ('lighthouse.bsGeoVal', 'geometry'),
        ('lighthouse.bsCalVal', 'calibration'),
    ):
        if var in latest:
            print(f'  Base stations {label:<11}: {mask_to_ids(latest[var])}')

    if status == 0:
        print('  -> No sweeps: are both base stations powered, in line of sight, on different channels?')
    elif status == 1:
        print('  -> Sweeps received but geometry/calibration missing: run the cfclient Lighthouse tab.')
    elif status == 2:
        print('  -> Firmware is feeding Lighthouse position to the estimator.')
    return latest


def wait_for_lighthouse_memory(cf, timeout=5.0):
    """The memory list is fetched after the connection; wait until the LH deck appears."""
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cf.mem.get_mems(MemoryElement.TYPE_LH):
            return True
        time.sleep(0.05)
    return False


def read_geometries(scf):
    """Step 3: read the base-station geometry stored on the Crazyflie (read-only)."""
    if not wait_for_lighthouse_memory(scf.cf):
        print('  No Lighthouse memory found: deck not detected.')
        return {}
    try:
        helper = LighthouseMemHelper(scf.cf)
    except Exception as exc:
        print(f'  Cannot read base-station memory: {exc}')
        return {}

    done = threading.Event()
    result = {}

    def _read_cb(geometries):
        result.update(geometries)
        done.set()

    helper.read_all_geos(_read_cb)
    if not done.wait(GEOMETRY_TIMEOUT_S):
        print('  Timeout while reading base-station geometry.')
        return {}

    valid = {bs: geo for bs, geo in result.items() if getattr(geo, 'valid', False)}
    if not valid:
        print('  No valid base-station geometry stored on the Crazyflie.')
        print('  Configure it in cfclient (Lighthouse tab -> Start set up, or Import configuration).')
        return result

    for bs_id in sorted(valid):
        origin = valid[bs_id].origin
        print(f'  BS {bs_id + 1}: origin x={origin[0]:+.3f}  y={origin[1]:+.3f}  z={origin[2]:+.3f} m')
    return result


def reset_estimator(scf, timeout=10.0):
    """Step 4 (optional): reset the position estimator and wait for a stable position."""
    print('  Resetting the position estimator. The Crazyflie must be still, propellers OFF.')
    scf.cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    scf.cf.param.set_value('kalman.resetEstimation', '0')

    lg = LogConfig('pos_reset', period_in_ms=100)
    for var in POS_VARS:
        lg.add_variable(var, 'float')

    window = []
    print(f'  Waiting up to {timeout:.0f} s for a stable position ...')
    with SyncLogger(scf, lg) as logger:
        t_end = time.monotonic() + timeout
        for _ts, data, _name in logger:
            window.append([data[v] for v in POS_VARS])
            window = window[-10:]
            if len(window) == 10:
                spread = max(max(col) - min(col) for col in zip(*window))
                if spread < STABLE_SPREAD_M:
                    print(f'  Stable: max spread {spread * 1000:.1f} mm over the last second.')
                    return True
            if time.monotonic() >= t_end:
                break

    print('  Still not stable: check the Lighthouse status before flying.')
    return False


def read_position(scf, seconds, csv_path=''):
    """Step 5: log the position estimate, print it live and summarise it."""
    lg = LogConfig('position', period_in_ms=100)
    for var in POS_VARS:
        lg.add_variable(var, 'float')

    raw_vars = []
    rate_vars = []

    print(f'  Logging stateEstimate for {seconds:.0f} s. Do not move the Crazyflie.')
    rows = []
    raw_rows = []
    rate_rows = []
    next_print = 0.0
    with SyncLogger(scf, lg) as logger:
        t0 = time.monotonic()
        t_end = t0 + seconds
        for _ts, data, _name in logger:
            now = time.monotonic()
            x, y, z = (data[v] for v in POS_VARS)
            rows.append((now - t0, x, y, z))
            if raw_vars:
                raw_rows.append([data[v] for v in raw_vars])
            if rate_vars:
                rate_rows.append([data[v] for v in rate_vars])
            if now >= next_print:
                print(f'\r  x={x:+.3f}  y={y:+.3f}  z={z:+.3f} m', end='', flush=True)
                next_print = now + 0.5
            if now >= t_end:
                break
    print()

    if csv_path:
        with open(csv_path, 'w', newline='') as handle:
            writer = csv.writer(handle)
            writer.writerow(('t_s', 'x_m', 'y_m', 'z_m'))
            writer.writerows(rows)
        print(f'  Saved {len(rows)} samples to {csv_path}')

    if not rows:
        print('  No position samples received.')
        return

    print(f'  samples: {len(rows)}')
    for axis, index in zip('xyz', range(1, 4)):
        values = [row[index] for row in rows]
        mean = sum(values) / len(values)
        if len(values) > 1:
            std = (sum((v - mean) ** 2 for v in values) / (len(values) - 1)) ** 0.5
        else:
            std = 0.0
        print(f'  {axis}: mean {mean:+.4f} m   std {std * 1000:.2f} mm')

    if raw_rows:
        means = [sum(col) / len(col) for col in zip(*raw_rows)]
        print('  raw LH (before fusion): '
              f'x={means[0]:+.4f}  y={means[1]:+.4f}  z={means[2]:+.4f} m')
    if rate_rows:
        means = [sum(col) / len(col) for col in zip(*rate_rows)]
        labels = [v.rsplit('.', 1)[1] for v in rate_vars]
        print('  LH rates: ' + '  '.join(f'{name}={value:.1f} Hz' for name, value in zip(labels, means)))


def main():
    parser = argparse.ArgumentParser(description='Read Lighthouse status, geometry and position (read-only).')
    parser.add_argument('uri', help='Crazyflie URI, e.g. radio://0/80/2M/E7E7E7E701')
    parser.add_argument('--seconds', type=float, default=10.0, help='position logging time (default 10)')
    parser.add_argument('--csv', default='', help='write position samples to this CSV file')
    parser.add_argument('--reset-estimator', action='store_true',
                        help='reset the position estimator first (Crazyflie still, propellers OFF)')
    args = parser.parse_args()

    cflib.crtp.init_drivers()

    print(f'[1/5] Connecting to {args.uri} ...')
    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            print('      connected, waiting for parameters ...')
            scf.wait_for_params()

            print('[2/5] Lighthouse status (read-only)')
            read_lh_status(scf)

            print('[3/5] Base-station geometry stored on the Crazyflie (read-only)')
            read_geometries(scf)

            print('[4/5] Position estimator reset')
            if args.reset_estimator:
                reset_estimator(scf)
            else:
                print('      skipped (read-only). Use --reset-estimator only with the drone still, props off.')

            print('[5/5] Position estimate (Lighthouse -> Kalman/UKF)')
            read_position(scf, args.seconds, args.csv)
    except Exception as exc:
        print(f'\nERROR: {exc}', file=sys.stderr)
        print('Crazyradio plugged in? cfclient closed (only one program can use the radio)? '
              'URI correct in config/crazyflie_hw.yaml?', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
