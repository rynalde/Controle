"""Basic flight with one Crazyflie: check battery and Lighthouse, take off, hover, land.

Before takeoff it checks, in order:
  1. battery
  2. propellers and battery under load (the motors spin briefly)
  3. the base station map
  4. the position estimate
  5. BOTH Lighthouse base stations
  6. that the drone reads z = 0

In flight it lands by itself if the battery gets low or a base station is lost,
and cuts the motors if the position is impossible or the drone cannot lift.

Usage:
  python3 src/basic_flight.py                     # check, take off to 0.5 m, hover 3 s, land
  python3 src/basic_flight.py --full-trajectory   # same, plus a square
  python3 src/basic_flight.py --fly-disable       # checks only, the motors never spin
  python3 src/basic_flight.py --sim               # simulator (config/crazyflie_sim.yaml)
  python3 src/basic_flight.py radio://0/80/2M/E7E7E7E702

Before every real flight the drone gets the room's base station map
(config/lighthouse.yaml) if its own map differs, so no drone flies on a stale
or guessed map. Make the room map once with tools/lh_geometry.py.

The steps live in modules next to this file:
  drone.py      connect, config, live state stream
  room_map.py   the room's base station map
  preflight.py  checks on the ground
  flight.py     takeoff, hover, square, land, in-flight safety
"""
import argparse
import sys
import time

import numpy as np

import cflib.crtp

from drone import ROOT, connect, get_default_uri, position, set_flight_params, start_logging
from flight import fly
from preflight import MAX_START_Z, check_battery, check_lighthouse, check_motors, reset_kalman
from room_map import use_room_map


def new_flight_log_path(uri):
    """out/flight_<last 2 chars of the URI>_<date>_<time>.csv"""
    drone_id = uri[-2:]
    timestamp = time.strftime('%Y%m%d_%H%M%S')
    path = ROOT / 'out' / f"flight_{drone_id}_{timestamp}.csv"
    path.parent.mkdir(exist_ok=True)
    return path


def check_hardware(scf, will_fly):
    """Ground checks that only make sense on a real drone (the simulator skips them)."""
    if will_fly:
        # Before the Kalman reset: the firmware pauses the estimator while the motors spin.
        check_motors(scf)

    use_room_map(scf.cf)

    print("Resetting the Kalman filter (keep the drone still) ...")
    reset_kalman(scf)  # waits until the position variance is stable

    check_lighthouse(scf)


def read_start_position(state, on_hardware):
    time.sleep(1.0)  # let the position estimate settle
    start = position(state)
    print(f"Start position: {np.round(start, 3)} m")

    start_z = start[2]
    if on_hardware and abs(start_z) > MAX_START_Z:
        raise RuntimeError(
            f"The drone is on the floor but reads z = {start_z:.2f} m: the room map does not fit. "
            "Did a base station move? Then make a new room map (README 6.1)."
        )
    return start


def run(uri, fly_disable, full_trajectory):
    on_hardware = not uri.startswith('udp://')  # the simulator talks over UDP
    will_fly = on_hardware and not fly_disable

    cflib.crtp.init_drivers()
    flight_log = new_flight_log_path(uri)

    print(f"Connecting to {uri} ...")
    # The log file opens first so it closes last:
    # the drone keeps sending data until the link is closed.
    with open(flight_log, 'w', newline='') as csv_file, connect(uri) as scf:
        set_flight_params(scf.cf)
        state, log = start_logging(scf.cf, on_hardware, csv_file)

        try:
            check_battery(state, will_fly=will_fly)
            if on_hardware:
                check_hardware(scf, will_fly)

            start = read_start_position(state, on_hardware)

            if fly_disable:
                print("All checks passed. --fly-disable: the motors stay off.")
                return 0

            return fly(scf.cf, state, start, full_trajectory)

        finally:
            log.stop()
            print(f"Flight log: {flight_log.relative_to(ROOT)}")


def parse_args():
    parser = argparse.ArgumentParser(description="Fly a single Crazyflie.")
    parser.add_argument('uri', nargs='?',
                        help="Crazyflie URI (default: from config/)")
    parser.add_argument('--sim', action='store_true',
                        help="fly in the simulator (config/crazyflie_sim.yaml)")
    parser.add_argument('--fly-disable', '--disable-fly', dest='fly_disable', action='store_true',
                        help="run the checks only, never spin the motors")
    parser.add_argument('--full-trajectory', action='store_true',
                        help="also fly a square")
    return parser.parse_args()


def main():
    # Print each line immediately, also through docker exec.
    sys.stdout.reconfigure(line_buffering=True)

    args = parse_args()
    uri = args.uri or get_default_uri(sim=args.sim)

    try:
        sys.exit(run(uri, args.fly_disable, args.full_trajectory))
    except RuntimeError as e:
        print(f"\nABORTED: {e}")
        sys.exit(1)


if __name__ == '__main__':
    main()
