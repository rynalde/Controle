import os
from pathlib import Path
import subprocess
import sys

BINDINGS = Path(os.environ.get('CF_BINDINGS_DIR', '/opt/cf-bindings/crazyflie-firmware'))


def test_cffirmware_imports():
    import cffirmware  # noqa: F401


def test_firmware_test_python():
    env = dict(os.environ, PYTHONPATH=f'{BINDINGS / "build"}:{os.environ.get("PYTHONPATH", "")}')
    r = subprocess.run([sys.executable, '-m', 'pytest', 'test_python/', '-q'], cwd=BINDINGS, env=env)
    assert r.returncode == 0
