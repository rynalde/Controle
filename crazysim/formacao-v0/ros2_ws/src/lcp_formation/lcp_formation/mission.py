"""Formation mission: take off, form a triangle, turn it, land.

All control logic is in lcp_formation_core; this node streams its output as cmd_position.
  ros2 run lcp_formation mission --law vs --phase-log out/phases.json
THIS FLIES. On real Crazyflies run it only after the pre-flight checklist in README.md.
"""
import argparse
import json

from crazyflie_py import Crazyswarm
from geometry_msgs.msg import Pose, PoseArray
import numpy as np

from lcp_formation_core import LAWS, polygon_offsets, targets, velocity_command

RATE_HZ = 20.0


def main():
    ap = argparse.ArgumentParser(allow_abbrev=False)
    ap.add_argument('--law', default='vs', choices=sorted(LAWS))
    ap.add_argument('--height', type=float, default=0.5)
    ap.add_argument('--side', type=float, default=0.6)
    ap.add_argument('--rotate-deg', type=float, default=90.0)
    ap.add_argument('--form-time', type=float, default=12.0)
    ap.add_argument('--rotate-time', type=float, default=8.0)
    ap.add_argument('--hold-time', type=float, default=6.0)
    ap.add_argument('--vmax', type=float, default=0.3, help='m/s')
    ap.add_argument('--lookahead', type=float, default=0.5,
                    help='s; position setpoint = position + lookahead * velocity command')
    ap.add_argument('--phase-log', default='')
    args, _ = ap.parse_known_args()  # the rest goes to rclpy (--ros-args ...)

    swarm = Crazyswarm()
    th, allcfs = swarm.timeHelper, swarm.allcfs
    cfs = sorted(allcfs.crazyflies, key=lambda cf: cf.prefix)
    pub = allcfs.create_publisher(PoseArray, '/formation/targets', 10)
    offsets = polygon_offsets(len(cfs), args.side)
    rot = np.radians(args.rotate_deg)
    phases = {}

    def positions():
        return np.array([cf.get_position() for cf in cfs])

    def publish(tgt):
        msg = PoseArray()
        msg.header.frame_id = 'world'
        msg.header.stamp = allcfs.get_clock().now().to_msg()
        for x, y, z in tgt:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
            msg.poses.append(pose)
        pub.publish(msg)

    def stream(name, duration, theta_of_s):
        t0 = th.time()
        while (s := th.time() - t0) < duration:
            theta = theta_of_s(s / duration)
            p = positions()
            u = velocity_command(args.law, p, center, theta, offsets, vmax=args.vmax)
            for cf, setpoint in zip(cfs, p + args.lookahead * u):
                cf.cmdPosition(setpoint, yaw=0.0)
            publish(targets(center, theta, offsets))
            th.sleepForRate(RATE_HZ)
        phases[name] = [t0, th.time()]

    # The server sets the YAML firmware_params on connect and starts pose logging only after that,
    # so a pose from every Crazyflie means enHighLevel/estimator/controller are applied.
    while not all(hasattr(cf, 'position') for cf in cfs):
        th.sleep(0.1)
    th.sleep(2.0)  # the estimator restarts when stabilizer.estimator is set; let it settle on the pose
    streaming = False
    try:
        t0 = th.time()
        allcfs.takeoff(targetHeight=args.height, duration=2.5)
        th.sleep(3.5)
        phases['takeoff'] = [t0, th.time()]
        low = [cf.prefix for cf in cfs if cf.get_position()[2] < args.height / 2]
        if low:  # e.g. firmware still in "Wait for sensor calibration"
            raise RuntimeError(f'takeoff failed for {low}; check the firmware console')
        center = np.r_[positions()[:, :2].mean(axis=0), args.height]
        streaming = True
        stream('form', args.form_time, lambda s: 0.0)
        stream('rotate', args.rotate_time, lambda s: rot * (1 - np.cos(np.pi * s)) / 2)
        stream('hold', args.hold_time, lambda s: rot)
    finally:
        t0 = th.time()
        if streaming:
            for cf in cfs:
                cf.notifySetpointsStop()
        allcfs.land(targetHeight=0.03, duration=3.0)
        th.sleep(4.0)
        phases['land'] = [t0, th.time()]
        if args.phase_log:
            with open(args.phase_log, 'w') as f:
                json.dump({'law': args.law, 'phases': phases}, f, indent=1)


if __name__ == '__main__':
    main()
