"""Formation metrics. Time series: t (T,), positions (T, N, 3), targets (T, N, 3)."""
import numpy as np


def formation_error(p, target):
    """Average distance between each Crazyflie and its target point. Works per sample or on series."""
    return np.linalg.norm(np.asarray(p) - np.asarray(target), axis=-1).mean(axis=-1)


def convergence_time(t, err, limit=0.05):
    """Time from t[0] until err stays below limit until the end. None if it never settles."""
    t, err = np.asarray(t), np.asarray(err)
    above = np.nonzero(err >= limit)[0]
    if len(above) == 0:
        return 0.0
    if above[-1] == len(err) - 1:
        return None
    return float(t[above[-1] + 1] - t[0])


def min_pairwise_distance(p):
    """Smallest distance between any two Crazyflies, per sample. p: (N, 3) or (T, N, 3)."""
    p = np.asarray(p)
    d = np.linalg.norm(p[..., :, None, :] - p[..., None, :, :], axis=-1)
    n = p.shape[-2]
    d[..., np.arange(n), np.arange(n)] = np.inf
    return d.min(axis=(-1, -2))
