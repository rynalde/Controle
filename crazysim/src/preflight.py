"""Pre-flight checks on the ground: battery, motors, position estimate, Lighthouse."""
import threading
import time

import yaml

from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncLogger import SyncLogger
from cflib.utils.reset_estimator import reset_estimator

from drone import CHARGED, CHARGING, DRONE, ROOT, base_station_ids

# Safety limits (battery limits: config/crazyflie_hw.yaml, see check_battery)
LIGHTHOUSE_LOST_TIME = 0.5   # s with fewer than 2 base stations before landing
MAX_START_Z = 0.1            # m, the drone starts on the floor; a bigger |z| means a wrong geometry


def check_battery(state, will_fly):
    """Warn when the battery is low; refuse takeoff when it is critical or USB is plugged in. The limits are
    Crazyswarm2's pre-flight battery check (chooser.py: voltage_warning / voltage_critical of the robot type)."""
    with open(ROOT / 'config' / 'crazyflie_hw.yaml') as f:
        config = yaml.safe_load(f)
    limits = config['robot_types'][config['robots'][DRONE]['type']]['battery']
    vbat = state['pm.vbat']
    print(f"Battery: {vbat:.2f} V")

    if state['pm.state'] in (CHARGING, CHARGED):
        problem = "USB is plugged in (charging). Unplug it before flying."
    elif vbat < limits['voltage_critical']:
        problem = f"LOW BATTERY ({vbat:.2f} V < {limits['voltage_critical']} V). Charge it before flying."
    else:
        if vbat < limits['voltage_warning']:
            print(f"WARNING: battery getting low ({vbat:.2f} V); the flight will be short.")
        return

    print(f"WARNING: {problem}")
    if will_fly:
        raise RuntimeError(f"Takeoff refused: {problem}")


def check_motors(scf):
    """Bitcraze's propeller and battery tests (cfclient Console tab buttons). Each motor spins alone for 50 ms,
    then all four together: unbalanced or cracked propellers and a worn battery fail. The drone stays down."""
    log = LogConfig(name='health', period_in_ms=100)
    log.add_variable('health.motorTestCount', 'uint16_t')
    log.add_variable('health.motorPass', 'uint8_t')     # bit 0 = M1 passed, ...
    log.add_variable('health.batteryPass', 'uint8_t')
    log.add_variable('health.batterySag', 'float')      # V lost under load; above 0.7 V fails
    print("Motor and battery test: the motors spin one by one, then together (hands clear) ...")
    with SyncLogger(scf, log) as logger:
        _t, data, _n = next(iter(logger))
        count = data['health.motorTestCount']
        scf.cf.param.set_value('health.startPropTest', '1')
        end = time.time() + 10.0   # about 4 s: 1 s per motor
        for _t, data, _n in logger:
            if data['health.motorTestCount'] != count:
                break
            if time.time() > end:
                raise RuntimeError("The propeller test did not finish in 10 s.")
        scf.cf.param.set_value('health.startBatTest', '1')
        end = time.time() + 1.0    # the test takes 50 ms
        for _t, data, _n in logger:
            if time.time() > end:
                break

    # The firmware only sets a motor's pass bit when health.propTestThreshold > 0, and its default is 0.
    judged = float(scf.cf.param.get_value('health.propTestThreshold')) > 0
    bad = [m + 1 for m in range(4) if judged and not data['health.motorPass'] & (1 << m)]
    verdict = 'not judged (health.propTestThreshold is 0 on this drone)' if not judged else \
        'OK' if not bad else f'FAIL on motor(s) {bad}'
    print(f"  Propellers: {verdict}, battery sag {data['health.batterySag']:.2f} V")
    if bad:
        raise RuntimeError(f"Propeller test failed on motor(s) {bad}: replace that propeller (cracked, bent, or "
                           "not pushed fully on) and check that the motor spins freely by hand.")
    if not data['health.batteryPass']:
        raise RuntimeError(f"Battery test failed: the voltage dropped {data['health.batterySag']:.2f} V under load "
                           "(more than 0.7 V). The battery is worn or not charged: use another one.")


def reset_kalman(scf, timeout=15.0):
    """Bitcraze's reset_estimator, but give up instead of waiting forever when no base station is seen."""
    worker = threading.Thread(target=reset_estimator, args=(scf,), daemon=True)
    worker.start()
    worker.join(timeout)
    if worker.is_alive():
        raise RuntimeError(f"The position did not settle in {timeout:.0f} s: is the Lighthouse deck LED green "
                           "(deck seated, base stations on and in view)?")


def check_lighthouse(scf, seconds=2.5):
    """Both base stations in use (short dropouts up to LIGHTHOUSE_LOST_TIME are normal). That the estimate
    converged is checked by Bitcraze's reset_estimator just before."""
    log = LogConfig(name='lighthouse', period_in_ms=100)
    log.add_variable('lighthouse.bsActive', 'uint16_t')

    print(f"Checking Lighthouse for {seconds} s ...")
    samples = []
    with SyncLogger(scf, log) as logger:
        end = time.time() + seconds
        for _timestamp, data, _name in logger:
            samples.append(data)
            if time.time() > end:
                break

    # Longest stretch with fewer than 2 base stations; samples are 100 ms apart.
    gap = longest_gap = 0
    for s in samples:
        gap = gap + 1 if len(base_station_ids(s['lighthouse.bsActive'])) < 2 else 0
        longest_gap = max(longest_gap, gap)
    longest_gap *= 0.1
    both = sum(len(base_station_ids(s['lighthouse.bsActive'])) == 2 for s in samples)
    print(f"  Both base stations in use: {both}/{len(samples)} samples, longest dropout {longest_gap:.1f} s")

    if longest_gap > LIGHTHOUSE_LOST_TIME:
        raise RuntimeError(f"Lighthouse: a base station was missing for {longest_gap:.1f} s. "
                           "Both must be powered, on different channels and in view of the drone.")
