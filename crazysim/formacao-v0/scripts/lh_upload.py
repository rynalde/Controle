#!/usr/bin/env python3
"""Fallback for "make lh-write": write a Lighthouse system config to each Crazyflie and store it in flash.

  python3 scripts/lh_upload.py config/lighthouse/lh_system.yaml radio://0/80/2M/E7E7E7E701 ...
No URIs: the URIs of config/crazyflies_hw.yaml. Radio only, no motors.
"""
from pathlib import Path
import sys
import threading

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.localization import LighthouseConfigWriter
import yaml

ROOT = Path(__file__).resolve().parents[1]


def hw_uris():
    cfg = yaml.safe_load((ROOT / 'config' / 'crazyflies_hw.yaml').read_text())
    return [r['uri'] for r in cfg['robots'].values() if r['enabled']]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    config, uris = sys.argv[1], sys.argv[2:] or hw_uris()
    cflib.crtp.init_drivers()
    failed = []
    for uri in uris:
        done, result = threading.Event(), {}

        def stored(success, result=result, done=done):
            result['ok'] = success
            done.set()

        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(ROOT / 'cache'))) as scf:
            LighthouseConfigWriter(scf.cf).write_and_store_config_from_file(stored, config)
            ok = done.wait(timeout=30.0) and result.get('ok', False)
        print(f'{uri}: {"stored" if ok else "FAILED"}')
        ok or failed.append(uri)
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
