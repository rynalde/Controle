"""Lighthouse V2 error model and ground-truth logger for the CrazySim MuJoCo pose sender.

Copied next to crazysim.py at image build time (see docker/Dockerfile). Approximation only.
  LH_ERROR_MODEL=<yaml>  -> perturb the external pose (only if the yaml has enabled: true)
  LCP_GT_LOG_DIR=<dir>   -> write true positions to <dir>/gt_cf<N>.csv at 20 Hz (wall-clock time)
"""
import os
import time

import numpy as np
import yaml


class LhErrorModel:
    def __init__(self, cfg, agent_id, dt):
        self.dt = dt
        self.period = 1.0 / cfg['rate_hz']
        self.sigma = cfg['jitter_sigma_m']
        self.rng = np.random.default_rng([cfg['seed'], agent_id])
        direction = self.rng.normal(size=3)
        self.bias = direction / np.linalg.norm(direction) * self.rng.uniform(0.0, cfg['bias_max_m'])
        drop = cfg.get('dropout') or {}
        self.drop_p = drop.get('probability_per_s', 0.0) if drop.get('enabled') else 0.0
        self.drop_dur = drop.get('duration_s', [0.0, 0.0])
        self._acc = self.period  # send on the first step
        self._drop_left = 0.0

    @classmethod
    def from_env(cls, agent_id, dt):
        path = os.environ.get('LH_ERROR_MODEL')
        if not path:
            return None
        with open(path) as f:
            cfg = yaml.safe_load(f)
        return cls(cfg, agent_id, dt) if cfg.get('enabled') else None

    def apply(self, pos):
        """Call once per physics step. Returns the pose to send, or None (not this step)."""
        self._acc += self.dt
        if self._acc < self.period:
            return None
        self._acc -= self.period
        if self._drop_left > 0.0:
            self._drop_left -= self.period
            return None
        if self.drop_p and self.rng.random() < self.drop_p * self.period:
            self._drop_left = self.rng.uniform(*self.drop_dur) - self.period
            return None
        return pos + self.bias + self.rng.normal(0.0, self.sigma, size=3)


class GroundTruthLogger:
    def __init__(self, path, dt, rate_hz=20.0):
        self.f = open(path, 'w', buffering=1)
        self.f.write('t,x,y,z\n')
        self.dt, self.period, self._acc = dt, 1.0 / rate_hz, 0.0

    @classmethod
    def from_env(cls, agent_id, dt):
        d = os.environ.get('LCP_GT_LOG_DIR')
        return cls(os.path.join(d, f'gt_cf{agent_id + 1}.csv'), dt) if d else None

    def log(self, pos):
        self._acc += self.dt
        if self._acc >= self.period:
            self._acc -= self.period
            self.f.write(f'{time.time():.4f},{pos[0]:.5f},{pos[1]:.5f},{pos[2]:.5f}\n')
