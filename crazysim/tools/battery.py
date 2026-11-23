#!/usr/bin/env python3
"""Show the battery of every Crazyflie in config/crazyflie_hw.yaml, or of the URIs given. No motors.

  python3 tools/battery.py
  python3 tools/battery.py radio://0/80/2M/E7E7E7E703
"""
from pathlib import Path
import sys

import yaml

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger

ROOT = Path(__file__).resolve().parents[1]
POWER_STATE = {0: 'on battery', 1: 'charging (USB)', 2: 'charged (USB)', 3: 'LOW', 4: 'shutting down'}


def read_battery(uri):
    log = LogConfig(name='battery', period_in_ms=100)
    log.add_variable('pm.vbat', 'float')
    log.add_variable('pm.batteryLevel', 'uint8_t')
    log.add_variable('pm.state', 'int8_t')
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(ROOT / 'cache'))) as scf:
        with SyncLogger(scf, log) as logger:
            for _timestamp, data, _name in logger:
                return data


def main():
    with open(ROOT / 'config' / 'crazyflie_hw.yaml') as f:
        uris = sys.argv[1:] or [robot['uri'] for robot in yaml.safe_load(f)['robots'].values()]
    (ROOT / 'cache').mkdir(exist_ok=True)
    cflib.crtp.init_drivers()
    for uri in uris:
        try:
            data = read_battery(uri)
        except Exception as e:  # one drone switched off must not hide the others
            print(f"{uri}:  not reachable ({e})")
            continue
        state = POWER_STATE.get(data['pm.state'], data['pm.state'])
        print(f"{uri}: {data['pm.batteryLevel']:3d} %  {data['pm.vbat']:.2f} V  {state}")


if __name__ == '__main__':
    main()
