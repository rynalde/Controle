"""Formation logic for the LCP Crazyflie project. Pure Python + numpy, no ROS imports."""
from .formation import (LAWS, consensus, leader_follower, polygon_offsets, rotation_z,
                        saturate, targets, velocity_command, virtual_structure)
from .metrics import convergence_time, formation_error, min_pairwise_distance

__all__ = ['LAWS', 'consensus', 'leader_follower', 'polygon_offsets', 'rotation_z', 'saturate',
           'targets', 'velocity_command', 'virtual_structure',
           'convergence_time', 'formation_error', 'min_pairwise_distance']
