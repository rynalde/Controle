"""The flight itself: take off, hover, optional square, land, with in-flight safety checks."""
import time

import numpy as np

from drone import LOW_POWER, base_station_ids, position
from preflight import LIGHTHOUSE_LOST_TIME

# Flight plan
HEIGHT = 0.5         # m
TAKEOFF_TIME = 5.0   # s (0.1 m/s to 0.5 m, gentle)
HOVER_TIME = 3.0     # s
MOVE_TIME = 3.0      # s per waypoint
LAND_TIME = 2.5      # s (0.2 m/s from 0.5 m)
TOLERANCE = 0.15     # m, allowed distance from a waypoint
SIDE = 0.5           # m, side of the square
SQUARE = [(SIDE, 0.0), (SIDE, SIDE), (0.0, SIDE), (0.0, 0.0)]

# In-flight safety limits
FENCE = 0.5                  # m, the estimate may leave the planned flight by this much before the motors stop
NO_LIFT_THRUST = 55000      # of 65535: above this for 0.5 s while still on the floor = cannot lift (hover ~40000)


class StopMotors(RuntimeError):
    """A failure where landing makes no sense (wrong position, or the drone cannot lift): motors off at once."""


def outside_flight_area(offset):
    """True if the estimate (relative to the start) is under the floor or far outside the planned flight."""
    return offset[2] < -0.15 or offset[2] > HEIGHT + FENCE or np.abs(offset[:2]).max() > SIDE + FENCE


def not_lifting(state, start):
    """True if the motors are near full power but the drone is still on the floor."""
    return state['stabilizer.thrust'] > NO_LIFT_THRUST and position(state)[2] - start[2] < 0.05


def wait_safely(state, start, seconds):
    """Sleep, but raise if the battery runs low, Lighthouse is lost (-> land), or the position is impossible or
    the drone cannot lift (-> motors off)."""
    lost_since = no_lift_since = None
    end = time.time() + seconds
    while time.time() < end:
        if outside_flight_area(position(state) - start):
            raise StopMotors(f"Position estimate {np.round(position(state), 2)} m is outside the flight area "
                             "(wrong base station map, or the drone tipped over or was pushed). Motors stopped.")
        if not_lifting(state, start):
            no_lift_since = no_lift_since or time.time()
            if time.time() - no_lift_since > 0.5:
                raise StopMotors(f"Motors near full power ({state['stabilizer.thrust']:.0f}/65535) but the drone "
                                 "does not lift: check the propellers (cracked, or on the wrong motors), the "
                                 "motors (spin freely?) and the battery. Motors stopped.")
        else:
            no_lift_since = None
        if state['pm.state'] == LOW_POWER:
            raise RuntimeError(f"Battery low in flight ({state['pm.vbat']:.2f} V).")

        # The simulator has no Lighthouse: count it as both base stations in use.
        if len(base_station_ids(state.get('lighthouse.bsActive', 0b11))) < 2:
            lost_since = lost_since or time.time()
            if time.time() - lost_since > LIGHTHOUSE_LOST_TIME:
                raise RuntimeError("Lighthouse: a base station was lost in flight.")
        else:
            lost_since = None
        time.sleep(0.05)


def fly(cf, state, start, full_trajectory):
    """Take off, hover, optionally fly a square, and always land. Returns the exit code."""
    commander = cf.high_level_commander
    above_start = start + [0.0, 0.0, HEIGHT]
    failures = []

    def check(name, goal):
        error = np.linalg.norm(position(state) - goal)
        print(f"{name:11s} goal {np.round(goal, 2)}  at {np.round(position(state), 3)}  "
              f"error {error:.3f} m  battery {state['pm.vbat']:.2f} V")
        if error > TOLERANCE:
            failures.append(name)
        return error <= TOLERANCE

    emergency = False
    try:
        # As Bitcraze's examples/autonomy/autonomous_sequence_high_level.py. The CF2.1 firmware does not require
        # arming (MOTORS_REQUIRE_ARMING defaults to n; only the brushless and Bolt builds set it).
        cf.supervisor.send_arming_request(True)
        time.sleep(1.0)
        print(f"\nTaking off to {HEIGHT} m ...")
        commander.takeoff(HEIGHT, TAKEOFF_TIME)
        wait_safely(state, start, TAKEOFF_TIME + 0.5)
        if not check('takeoff', above_start):
            raise RuntimeError("Takeoff position out of tolerance.")

        print(f"Hovering for {HOVER_TIME} s ...")
        wait_safely(state, start, HOVER_TIME)
        check('hover', above_start)

        if full_trajectory:
            for i, (dx, dy) in enumerate(SQUARE, 1):
                goal = start + [dx, dy, HEIGHT]
                commander.go_to(*goal, yaw=0.0, duration_s=MOVE_TIME)
                wait_safely(state, start, MOVE_TIME + 0.5)
                check(f'square {i}', goal)
    except StopMotors:
        emergency = True
        raise
    finally:
        if emergency:
            # Landing would follow a wrong estimate (that is how a drone hit the ceiling) or push a drone that
            # cannot lift: cut the motors.
            commander.stop()
        else:
            print("Landing ...")
            commander.land(0.0, LAND_TIME)
            time.sleep(LAND_TIME + 0.5)
            commander.stop()

    check('land', start)
    print('PASS' if not failures else f'FAIL: {failures}')
    return 0 if not failures else 1
