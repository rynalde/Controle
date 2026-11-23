"""SITL: 3 CrazySim Crazyflies (MuJoCo) + Crazyswarm2 cflib backend fly the triangle mission.

A new simulator is started for each test and stopped after it (scripts/sitl_run.py). Results: out/sitl/<case>/
"""
import json
import os
from pathlib import Path

import pytest

from scripts.sitl_run import run

ROOT = Path(__file__).resolve().parents[2]
MODEL = os.environ.get('SITL_MODEL', 'cf2x_L250')  # cf21B_500 for the Crazyflie 2.1 Brushless


@pytest.mark.parametrize('case,lh_model,limit', [('ideal', False, 0.05), ('lh_model', True, 0.08)])
def test_triangle(case, lh_model, limit):
    out = ROOT / 'out' / 'sitl' / case
    rc = run(out, 'vs', lh_model, MODEL)
    assert rc == 0, (out / 'mission.log').read_text()[-2000:]
    m = json.loads((out / 'metrics.json').read_text())
    assert m['source'] == 'ground_truth'
    assert m['formation_error_m'] < limit
    assert m['convergence_time_s'] is not None and m['convergence_time_s'] < 10.0
    assert m['min_distance_m'] > 0.3
