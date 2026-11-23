"""Connecting to a Crazyflie and streaming its state: the link every flight script needs."""
import csv
from contextlib import contextmanager
from pathlib import Path
import threading

import numpy as np
import yaml

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

ROOT = Path(__file__).resolve().parents[1]
DRONE = 'cf3'        # which robot of config/crazyflie_hw.yaml to fly (the simulator always uses its cf1)

# pm.state values from the firmware
CHARGING, CHARGED, LOW_POWER = 1, 2, 3


@contextmanager
def connect(uri):
    """SyncCrazyflie, with a clear message instead of cflib's bare 'Too many packets lost' traceback."""
    (ROOT / 'cache').mkdir(exist_ok=True)
    scf = SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(ROOT / 'cache')))
    try:
        scf.open_link()
    except Exception as e:  # cflib raises a bare Exception when the drone does not answer
        reason = str(e).splitlines()[0]  # cflib appends whole tracebacks to its message
        raise RuntimeError(f"No answer from {uri} ({reason}). Is the Crazyradio plugged in, the drone switched "
                           "on and in range, and are cfclient and make hw closed? Check with make battery.") from e
    try:
        scf.wait_for_params()
        yield scf
    finally:
        scf.close_link()


def get_default_uri(sim=False):
    """Read the URI from config/crazyflie_hw.yaml (or crazyflie_sim.yaml). No fallback: a guess could
    fly a real drone when the simulator was meant."""
    config_file = ROOT / 'config' / ('crazyflie_sim.yaml' if sim else 'crazyflie_hw.yaml')
    with open(config_file) as f:
        return yaml.safe_load(f)['robots']['cf1' if sim else DRONE]['uri']


def base_station_ids(mask):
    """Lighthouse bit mask -> list of base station numbers (bit 0 = BS 1)."""
    return [i + 1 for i in range(16) if mask & (1 << i)]


def position(state):
    return np.array([state['stateEstimate.x'], state['stateEstimate.y'], state['stateEstimate.z']])


def set_flight_params(cf):
    """High-level commander for takeoff/go_to/land. Kalman + PID are already the default on the
    real drone, but the simulator needs them set."""
    cf.param.set_value('commander.enHighLevel', '1')
    cf.param.set_value('stabilizer.estimator', '2')   # Kalman
    cf.param.set_value('stabilizer.controller', '1')  # PID


def start_logging(cf, is_hw, csv_file):
    """Stream position, battery, thrust and Lighthouse values every 20 ms into a dict (latest values) and
    into csv_file (the flight log, one row per sample)."""
    state = {}
    got_data = threading.Event()
    rows = csv.writer(csv_file)

    def on_data(timestamp, data, _logconf):
        state.update(data)
        rows.writerow([timestamp, *data.values()])
        got_data.set()

    log = LogConfig(name='state', period_in_ms=20)
    for name in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z', 'pm.vbat', 'stabilizer.thrust'):
        log.add_variable(name, 'float')
    log.add_variable('pm.state', 'int8_t')
    if is_hw:
        log.add_variable('lighthouse.bsActive', 'uint16_t')  # base stations used for the position
    rows.writerow(['time_ms'] + [v.name for v in log.variables])
    cf.log.add_config(log)
    log.data_received_cb.add_callback(on_data)
    log.start()

    if not got_data.wait(timeout=10.0):
        log.stop()
        raise RuntimeError("No data from the drone after 10 s.")
    return state, log
