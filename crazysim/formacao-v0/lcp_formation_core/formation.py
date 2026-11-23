"""Formation geometry and control laws.

Positions are (N, 3) arrays in the world frame. Each law returns a velocity command (N, 3).
The formation is a set of planar offsets around a center, rotated by yaw angle theta, at height z.
"""
import numpy as np


def polygon_offsets(n, side):
    """Vertices of a regular n-gon with the given side, centered at the origin. Vertex 0 on +y."""
    radius = side / (2.0 * np.sin(np.pi / n))
    ang = np.pi / 2 + 2 * np.pi * np.arange(n) / n
    return np.stack([radius * np.cos(ang), radius * np.sin(ang), np.zeros(n)], axis=1)


def rotation_z(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def targets(center, theta, offsets):
    """Target point of each Crazyflie: center + R(theta) * offset."""
    return np.asarray(center, float) + offsets @ rotation_z(theta).T


def saturate(u, vmax):
    """Limit the norm of each row of u to vmax."""
    norm = np.linalg.norm(u, axis=1, keepdims=True)
    return u * np.minimum(1.0, vmax / np.maximum(norm, 1e-12))


def virtual_structure(p, center, theta, offsets, k=1.0):
    """Each Crazyflie tracks its own point of a rigid virtual structure."""
    return k * (targets(center, theta, offsets) - p)


def leader_follower(p, center, theta, offsets, k=1.0, leader=0):
    """The leader tracks its structure point; followers keep their offset to the measured leader."""
    d = offsets @ rotation_z(theta).T
    goal = p[leader] + d - d[leader]
    goal[leader] = np.asarray(center, float) + d[leader]
    return k * (goal - p)


def consensus(p, center, theta, offsets, k=1.0, k_ref=0.5, adjacency=None):
    """Displacement-based consensus on xi = p - d, plus a reference term to the center.

    u_i = -k * sum_j a_ij ((p_i - d_i) - (p_j - d_j)) + k_ref * (center - (p_i - d_i))
    """
    n = len(p)
    a = np.ones((n, n)) - np.eye(n) if adjacency is None else np.asarray(adjacency, float)
    xi = p - offsets @ rotation_z(theta).T
    lap = np.diag(a.sum(axis=1)) - a
    return -k * lap @ xi + k_ref * (np.asarray(center, float) - xi)


LAWS = {'vs': virtual_structure, 'lf': leader_follower, 'consensus': consensus}


def velocity_command(law, p, center, theta, offsets, vmax=0.3, **gains):
    return saturate(LAWS[law](np.asarray(p, float), center, theta, offsets, **gains), vmax)
