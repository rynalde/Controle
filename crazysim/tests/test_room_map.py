"""basic_flight copies the room map onto a drone only when the drone's own map differs."""
from pathlib import Path
import sys

from cflib.crazyflie.mem import LighthouseBsGeometry

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from room_map import same_map  # noqa: E402


def geo(x, y, z):
    g = LighthouseBsGeometry()
    g.origin = [x, y, z]
    g.rotation_matrix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    g.valid = True
    return g


def test_same_map():
    room = {0: geo(-0.97, -0.68, 2.56), 1: geo(0.85, 0.82, 2.55)}
    assert same_map({0: geo(-0.9700001, -0.68, 2.56), 1: geo(0.85, 0.82, 2.55)}, room)   # float32 round trip
    assert not same_map({0: geo(0.85, 0.82, 2.55), 1: geo(-0.97, -0.68, 2.56)}, room)    # BS 1/2 swapped
    assert not same_map({0: geo(0.97, 0.68, 2.56), 1: geo(0.85, 0.82, 2.55)}, room)      # mirrored BS 1
    assert not same_map({0: geo(-0.97, -0.68, 2.56)}, room)                              # BS 2 missing
