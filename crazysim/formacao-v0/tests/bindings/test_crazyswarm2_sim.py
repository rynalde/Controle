"""Crazyswarm2 backend:=sim (firmware bindings) with config/crazyflies_sim.yaml: takeoff, go_to, land."""
from pathlib import Path
import subprocess

from tests.procs import start, stop

OUT = Path(__file__).resolve().parents[2] / 'out' / 'bindings'


def test_takeoff_goto_land():
    OUT.mkdir(parents=True, exist_ok=True)
    server = start(['ros2', 'launch', 'lcp_formation', 'crazyswarm.launch.py', 'config:=sim', 'backend:=sim'],
                   OUT / 'crazyswarm_sim.log')
    try:
        with open(OUT / 'smoke.log', 'w') as log:
            r = subprocess.run(['ros2', 'run', 'lcp_formation', 'smoke', '--ros-args', '-p', 'use_sim_time:=True'],
                               stdout=log, stderr=subprocess.STDOUT, timeout=120)
    finally:
        stop(server)
    print((OUT / 'smoke.log').read_text())
    assert r.returncode == 0
