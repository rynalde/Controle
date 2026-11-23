#!/usr/bin/env python3
"""One SITL run: CrazySim (MuJoCo, 3 Crazyflies) + Crazyswarm2 cflib backend + formation mission + analysis.

  python3 scripts/sitl_run.py --law consensus [--lh-model] [--model cf2x_L250] [--out out/sitl/demo]
The MuJoCo viewer opens on $DISPLAY; without a display the simulator runs headless.
A new simulator is started for the run and stopped after it. Results: <out>/metrics.json, CSV, PNG.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tests.procs import start, stop  # noqa: E402

SIM = Path(os.environ.get('CRAZYSIM_DIR', '/opt/CrazySim/crazyflie-firmware')) / 'tools' / 'crazyflie-simulation'
TOPICS = ['/cf1/pose', '/cf2/pose', '/cf3/pose', '/formation/targets']


def run(out, law='vs', lh_model=False, model='cf2x_L250', mission_args=()):
    """Returns the mission exit code. Writes everything into out/."""
    shutil.rmtree(out, ignore_errors=True)
    (out / 'gt').mkdir(parents=True)
    shutil.copy(ROOT / 'sim' / 'spawn' / 'triangle.txt', SIM / 'drone_spawn_list' / 'triangle.txt')

    env = dict(os.environ, LCP_GT_LOG_DIR=str(out / 'gt'))
    if lh_model:
        cfg = yaml.safe_load((ROOT / 'config' / 'lh_error_model.yaml').read_text())
        cfg['enabled'] = True
        (out / 'lh_error_model.yaml').write_text(yaml.safe_dump(cfg))
        env['LH_ERROR_MODEL'] = str(out / 'lh_error_model.yaml')

    sim_cmd = ['bash', str(SIM / 'simulator_files' / 'mujoco' / 'launch' / 'sitl_multiagent_text.sh'),
               '-m', model, '-f', 'triangle.txt', '--sensor-noise', '--ground-effect', '--downwash']
    if not os.environ.get('DISPLAY'):
        # No viewer (sim/patches/0002). Xvfb was tried: its software OpenGL renders inside the physics loop, RTF ~0.02.
        env['CRAZYSIM_VIS'] = ''

    procs = []
    try:
        procs.append(start(sim_cmd, out / 'sim.log', env))
        time.sleep(8)
        procs.append(start(['ros2', 'launch', 'lcp_formation', 'crazyswarm.launch.py',
                            'config:=sim', 'backend:=cflib'], out / 'crazyswarm.log'))
        procs.append(start(['ros2', 'bag', 'record', '-o', str(out / 'bag')] + TOPICS, out / 'bag.log'))
        with open(out / 'mission.log', 'w') as log:
            rc = subprocess.run(['ros2', 'run', 'lcp_formation', 'mission', '--law', law,
                                 '--phase-log', str(out / 'phases.json'), *mission_args],
                                stdout=log, stderr=subprocess.STDOUT, timeout=180).returncode
    finally:
        for p in reversed(procs):
            stop(p)
        subprocess.run(['pkill', '-x', 'cf2'])
    if rc == 0:
        subprocess.run([sys.executable, str(ROOT / 'scripts' / 'analyze_run.py'), str(out)], check=True)
    return rc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--law', default='vs', help='vs, lf or consensus')
    ap.add_argument('--lh-model', action='store_true', help='enable the Lighthouse error model')
    ap.add_argument('--model', default=os.environ.get('SITL_MODEL', 'cf2x_L250'), help='cf21B_500 = 2.1 Brushless')
    ap.add_argument('--out', type=Path, default=None)
    a, mission_args = ap.parse_known_args()  # unknown args go to the mission (e.g. --side 0.8)
    out = a.out or ROOT / 'out' / 'sitl' / f'{a.law}{"_lh" if a.lh_model else ""}'
    rc = run(out, a.law, a.lh_model, a.model, mission_args)
    print(f'results in {out}' if rc == 0 else f'mission failed (exit {rc}), see {out}/mission.log')
    sys.exit(rc)


if __name__ == '__main__':
    main()
