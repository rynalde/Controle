"""The in-flight fence of basic_flight: impossible positions must stop the motors, normal flight must not."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from flight import HEIGHT, SIDE, outside_flight_area  # noqa: E402


def test_flight_area():
    assert not outside_flight_area(np.array([0.0, 0.0, 0.0]))               # on the ground
    assert not outside_flight_area(np.array([SIDE, SIDE, HEIGHT + 0.05]))    # square corner, small overshoot
    assert outside_flight_area(np.array([0.579, -0.2, -0.626]))              # 2026-11-03: E701 hit the ceiling
    assert outside_flight_area(np.array([0.0, 0.0, HEIGHT + 1.0]))           # far too high
    assert outside_flight_area(np.array([2.0, 0.0, HEIGHT]))                 # far outside the square



def test_not_lifting():
    from flight import not_lifting
    start = np.array([-0.004, 0.004, 0.018])
    on_floor = {'stateEstimate.x': 0.031, 'stateEstimate.y': 0.083, 'stateEstimate.z': 0.016}
    assert not_lifting({**on_floor, 'stabilizer.thrust': 63872}, start)      # 2026-11-03 E701 log, t=11.7 s
    assert not not_lifting({**on_floor, 'stabilizer.thrust': 36000}, start)  # motors spinning up: normal
    flying = {'stateEstimate.x': 0.0, 'stateEstimate.y': 0.0, 'stateEstimate.z': 0.5}
    assert not not_lifting({**flying, 'stabilizer.thrust': 60000}, start)    # high thrust but flying: fine
