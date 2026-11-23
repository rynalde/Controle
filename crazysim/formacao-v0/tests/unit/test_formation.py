import numpy as np
import pytest

from lcp_formation_core import (convergence_time, formation_error, min_pairwise_distance,
                                polygon_offsets, targets, velocity_command)

SPAWN = np.array([[0.0, 0.693, 0.0], [-0.6, -0.346, 0.0], [0.6, -0.346, 0.0]])  # sim/spawn/triangle.txt
CENTER = np.array([0.0, 0.0, 0.5])


def simulate(law, theta_of_t, t_end=20.0, dt=0.05, p0=SPAWN + [0, 0, 0.5]):
    """Single-integrator Crazyflies under a formation law (0.6 m triangle)."""
    offsets = polygon_offsets(3, 0.6)
    t = np.arange(0.0, t_end, dt)
    p, ps, ts = p0.copy(), [], []
    for tk in t:
        th = theta_of_t(tk)
        ps.append(p.copy())
        ts.append(targets(CENTER, th, offsets))
        p = p + dt * velocity_command(law, p, CENTER, th, offsets, vmax=0.3)
    return t, np.array(ps), np.array(ts)


def test_triangle_offsets_have_requested_side():
    off = polygon_offsets(3, 0.6)
    assert min_pairwise_distance(off) == pytest.approx(0.6)
    assert np.allclose(off.mean(axis=0), 0.0)


def test_formation_error_is_mean_distance():
    p = np.zeros((3, 3))
    tgt = np.array([[0.03, 0, 0], [0, 0.04, 0], [0, 0, 0.05]])
    assert formation_error(p, tgt) == pytest.approx(0.04)


def test_convergence_time():
    t = np.arange(10.0)
    err = np.array([0.3, 0.2, 0.04, 0.06, 0.04, 0.03, 0.02, 0.01, 0.01, 0.01])
    assert convergence_time(t, err, 0.05) == 4.0      # leaves the band at t=3, stays below from t=4
    assert convergence_time(t, np.full(10, 0.01)) == 0.0
    assert convergence_time(t, np.full(10, 0.1)) is None


def test_min_pairwise_distance_series():
    p = np.array([[[0, 0, 0], [1, 0, 0], [0, 2, 0]], [[0, 0, 0], [0.2, 0, 0], [5, 5, 0]]], float)
    assert np.allclose(min_pairwise_distance(p), [1.0, 0.2])


@pytest.mark.parametrize('law', ['vs', 'lf', 'consensus'])
def test_law_converges_to_triangle(law):
    t, p, tgt = simulate(law, lambda tk: 0.0)
    err = formation_error(p, tgt)
    assert err[-1] < 0.005
    assert convergence_time(t, err, 0.05) < 10.0
    assert min_pairwise_distance(p).min() > 0.3


@pytest.mark.parametrize('law', ['vs', 'lf', 'consensus'])
def test_law_follows_90_degree_rotation(law):
    def theta(tk):  # hold 8 s, rotate 90 deg in 8 s, hold
        return np.pi / 2 * np.clip((tk - 8.0) / 8.0, 0.0, 1.0)
    t, p, tgt = simulate(law, theta, t_end=24.0)
    err = formation_error(p, tgt)
    assert err[t > 20.0].max() < 0.01
    assert min_pairwise_distance(p).min() > 0.3


def test_saturation_limits_speed():
    u = velocity_command('vs', SPAWN * 10, CENTER, 0.0, polygon_offsets(3, 0.6), vmax=0.3)
    assert np.linalg.norm(u, axis=1).max() <= 0.3 + 1e-9
