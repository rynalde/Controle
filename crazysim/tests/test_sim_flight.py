"""Simulator test: CrazySim + Crazyswarm2 server + basic_flight must pass (exit code 0).

Runs without the 3D viewer. Logs: out/test/sim.log and out/test/flight.log.
"""
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'out' / 'test'


def test_basic_flight():
    OUT.mkdir(parents=True, exist_ok=True)
    env = {k: v for k, v in os.environ.items() if k != 'DISPLAY'}  # headless simulator
    sim = subprocess.Popen(['bash', str(ROOT / 'tools' / 'sim.sh'), '--no-server'], env=env, start_new_session=True,
                           stdout=open(OUT / 'sim.log', 'w'), stderr=subprocess.STDOUT)
    time.sleep(1)
    # tools/sim.sh exits at once if a simulator is already running; flying then would use the wrong one.
    assert sim.poll() is None, (OUT / 'sim.log').read_text()
    time.sleep(7)  # the simulated firmware needs a few seconds to boot
    try:
        with open(OUT / 'flight.log', 'w') as log:
            rc = subprocess.run(['python3', str(ROOT / 'src' / 'basic_flight.py'), '--sim', '--full-trajectory'],
                                stdout=log, stderr=subprocess.STDOUT, timeout=120).returncode
    finally:
        os.killpg(sim.pid, signal.SIGINT)
        try:
            sim.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        subprocess.run(['pkill', '-x', 'cf2'])  # SITL firmware, in case the launcher did not stop it
    flight = (OUT / 'flight.log').read_text()
    print(flight)
    assert rc == 0, flight[-2000:]
