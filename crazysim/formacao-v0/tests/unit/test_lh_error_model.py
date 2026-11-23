import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim' / 'patches'))
from lh_error_model import LhErrorModel  # noqa: E402

CFG = yaml.safe_load((ROOT / 'config' / 'lh_error_model.yaml').read_text())
DT = 0.001  # CrazySim physics step


def run(cfg, agent_id=0, seconds=10.0):
    m = LhErrorModel(cfg, agent_id, DT)
    out = [m.apply(np.zeros(3)) for _ in range(int(seconds / DT))]
    return m, out


def test_off_by_default():
    assert CFG['enabled'] is False


def test_rate_bias_and_jitter():
    m, out = run(CFG)
    sent = np.array([o for o in out if o is not None])
    assert len(sent) == pytest.approx(500, abs=1)                  # 50 Hz for 10 s
    assert 0.0 <= np.linalg.norm(m.bias) <= CFG['bias_max_m']
    assert np.allclose(sent.mean(axis=0), m.bias, atol=1e-4)
    assert (sent - m.bias).std() == pytest.approx(CFG['jitter_sigma_m'], rel=0.1)


def test_fixed_seed_is_repeatable_and_per_crazyflie():
    _, a = run(CFG, 0, 1.0)
    _, b = run(CFG, 0, 1.0)
    m1, _ = run(CFG, 1, 0.1)
    m2, _ = run(CFG, 2, 0.1)
    assert all((x is None and y is None) or np.array_equal(x, y) for x, y in zip(a, b))
    assert not np.allclose(m1.bias, m2.bias)


def test_dropouts_remove_samples():
    cfg = dict(CFG, dropout={'enabled': True, 'probability_per_s': 0.5, 'duration_s': [0.2, 0.2]})
    _, out = run(cfg, seconds=20.0)
    sent = sum(o is not None for o in out)
    assert 0 < sent < 1000                                         # fewer than 50 Hz * 20 s
