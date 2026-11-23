"""Smoke test: takeoff, go_to, land for all Crazyflies. Exit code 0 when all checks pass.

Positions come from TF (world -> <name>), which both the sim and the cflib backends publish.
  ros2 run lcp_formation smoke --ros-args -p use_sim_time:=True
"""
import sys

from crazyflie_py import Crazyswarm
import numpy as np
import rclpy.time
import tf2_ros

TOL = 0.1  # m


def main():
    swarm = Crazyswarm()
    th, allcfs = swarm.timeHelper, swarm.allcfs
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, allcfs)  # spun by timeHelper.sleep()

    def pos(cf):
        tr = buf.lookup_transform('world', cf.prefix.lstrip('/'), rclpy.time.Time()).transform
        return np.array([tr.translation.x, tr.translation.y, tr.translation.z])

    failures = []

    def check(name, ok):
        print(f'[smoke] {"PASS" if ok else "FAIL"} {name}', flush=True)
        ok or failures.append(name)

    th.sleep(2.0)
    allcfs.takeoff(targetHeight=0.5, duration=2.0)
    th.sleep(3.0)
    for cf in allcfs.crazyflies:
        check(f'{cf.prefix} takeoff z={pos(cf)[2]:.3f}', abs(pos(cf)[2] - 0.5) < TOL)

    goals = {cf.prefix: pos(cf) + [0.3, 0.0, 0.0] for cf in allcfs.crazyflies}
    for cf in allcfs.crazyflies:
        cf.goTo(goals[cf.prefix], 0.0, 2.0)
    th.sleep(3.0)
    for cf in allcfs.crazyflies:
        err = np.linalg.norm(pos(cf) - goals[cf.prefix])
        check(f'{cf.prefix} go_to err={err:.3f}', err < TOL)

    allcfs.land(targetHeight=0.03, duration=2.0)
    th.sleep(3.0)
    for cf in allcfs.crazyflies:
        check(f'{cf.prefix} land z={pos(cf)[2]:.3f}', pos(cf)[2] < TOL)

    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
