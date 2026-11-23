#!/usr/bin/env python3
"""Make the room's base station map, config/lighthouse.yaml (cfclient's file format).

The base stations are fixed, so the room has ONE map. src/basic_flight.py copies it onto every drone
before flying (only when the drone's own map differs), as Bitcraze's examples/lighthouse/upload_geos.py does.

  python3 tools/lh_geometry.py [uri] --solve   # NEW room map, Bitcraze's multi-sample geometry estimation
  python3 tools/lh_geometry.py radio://0/80/2M/E7E7E7E702 --save   # this drone's map becomes the room map

--solve follows Bitcraze's examples/lighthouse/multi_bs_geometry_estimation.py (cflib 0.1.34, copied unchanged
next to this file) step by step: origin, 1 m along +x, points on the floor (XY plane), then points in the
flight space. One spot alone always has a mirror-image answer per base station; the extra samples resolve it.
The map is written only when cflib says the solution is OK (progress_is_ok). Wait about 20 s after switching
the drone on so it has received the base station calibration (Bitcraze's Lighthouse tutorial).
--save only from a drone whose map is proven (square flight went right).
Without an address it uses the drone that make flight flies (DRONE in src/drone.py).
"""
import argparse
from pathlib import Path
import sys
import time

import cflib.crtp
from cflib.crazyflie.mem import LighthouseBsGeometry
from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
from cflib.localization.lighthouse_geo_estimation_manager import LhGeoEstimationManager, LhGeoInputContainer
from cflib.localization.lighthouse_sweep_angle_reader import LighthouseMatchedSweepAngleReader
from cflib.localization.lighthouse_types import LhDeck4SensorPositions
from cflib.localization.user_action_detector import UserActionDetector

from multi_bs_geometry_estimation import (REFERENCE_DIST, get_multiple_recordings, get_recording,  # Bitcraze's
                                          print_solution)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from drone import connect, get_default_uri  # noqa: E402  (one copy of each)
from room_map import ROOM_MAP, read_map, write_map  # noqa: E402


def print_map(geos):
    for bs, geo in sorted(geos.items()):
        print(f'  BS {bs + 1}: {[round(v, 3) for v in geo.origin]} m')


def estimate(scf):
    """Bitcraze's connect_and_estimate(), steps 2-5, keeping the latest solution instead of uploading each one."""
    container = LhGeoInputContainer(LhDeck4SensorPositions.positions)
    container.enable_auto_save(str(ROOT / 'out' / 'lh_geo_sessions'))  # the samples, to re-solve from file
    latest = []

    def on_solution(solution):
        print_solution(solution)
        latest[:] = [solution]

    thread = LhGeoEstimationManager.SolverThread(container, is_done_cb=on_solution)
    thread.start()
    try:
        print('Step 2. Put the Crazyflie where you want the origin of your coordinate system.')
        container.set_origin_sample(get_recording(scf))
        print(f'Step 3. Put the Crazyflie on the positive X-axis, exactly {REFERENCE_DIST} meters from the origin. '
              'This position defines the direction of the X-axis, but it is also used for scaling the system.')
        container.set_x_axis_sample(get_recording(scf))
        print('Step 4. Put the Crazyflie somewhere in the XY-plane, but not on the X-axis.')
        print('Multiple samples can be recorded if you want to.')
        container.set_xy_plane_samples(get_multiple_recordings(scf))

        print('\nStep 5. We will now record data from the space you plan to fly in and optimize the base station '
              'geometry based on this data. Sample a position by quickly rotating the Crazyflie '
              'around the Z-axis. This will trigger a measurement of the base station angles. ')

        def matched_angles_cb(sample):
            print('Position stored')
            scf.cf.platform.send_user_notification(True)
            container.append_xyz_space_samples([sample])
            scf.cf.platform.send_user_notification()

        def timeout_cb():
            print('Timeout, no angles received. Please try again.')
            scf.cf.platform.send_user_notification(False)

        angle_reader = LighthouseMatchedSweepAngleReader(scf.cf, matched_angles_cb, timeout_cb=timeout_cb)
        detector = UserActionDetector(scf.cf, cb=lambda: (print('Sampling...'), angle_reader.start(timeout=1.0)))
        detector.start()
        input('Press return to terminate the script when all required positions have been sampled.')
        detector.stop()
        time.sleep(1.0)  # let the solver thread finish the last sample
    finally:
        thread.stop()

    if not latest or not latest[0].progress_is_ok:
        sys.exit('No usable solution (cflib progress_is_ok is False): nothing written. Record more samples.')
    if not latest[0].has_converged:
        print('WARNING: the solution has not converged; cflib says to treat it with more caution.')
    geos = {}
    for bs, pose in latest[0].bs_poses.items():  # Bitcraze's upload_geometry()
        geo = LighthouseBsGeometry()
        geo.origin = pose.translation.tolist()
        geo.rotation_matrix = pose.rot_matrix.tolist()
        geo.valid = True
        geos[bs] = geo
    return geos


def main():
    parser = argparse.ArgumentParser(description="Make the room's base station map (config/lighthouse.yaml).")
    parser.add_argument('uri', nargs='?', default=get_default_uri())
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--save', action='store_true', help="save this drone's map as the room map")
    mode.add_argument('--solve', action='store_true', help="new map, Bitcraze's multi-sample geometry estimation")
    args = parser.parse_args()

    cflib.crtp.init_drivers()
    with connect(args.uri) as scf:
        geos, calibs = read_map(scf.cf)
        print(f'Map on {args.uri} now:')
        print_map(geos)
        stamp = int(time.time())
        backup = ROOT / 'out' / f'lighthouse_backup_{args.uri[-2:]}_{stamp}.yaml'
        backup.parent.mkdir(exist_ok=True)
        LighthouseConfigFileManager.write(str(backup), geos, calibs)  # cfclient can import it back
        print(f'Backed up to {backup.relative_to(ROOT)}')

        if args.save:
            if len(geos) < 2:
                sys.exit('This drone has fewer than 2 base stations in its map; nothing saved.')
            LighthouseConfigFileManager.write(str(ROOM_MAP), geos, calibs)
            print(f'Saved as the room map: {ROOM_MAP.relative_to(ROOT)}. Every drone gets it before flying.')
            return

        geos = estimate(scf)
        write_map(scf.cf, geos)
        if ROOM_MAP.exists():
            ROOM_MAP.replace(ROOT / 'out' / f'lighthouse_room_backup_{stamp}.yaml')
        LighthouseConfigFileManager.write(str(ROOM_MAP), geos, calibs)
        print('New room map, on this drone and in config/lighthouse.yaml (old one backed up in out/):')
        print_map(geos)


if __name__ == '__main__':
    try:
        main()
    except RuntimeError as e:
        sys.exit(f'ERROR: {e}')
