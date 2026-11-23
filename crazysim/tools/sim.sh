#!/usr/bin/env bash
# Start the simulator (CrazySim + MuJoCo, one Crazyflie) and the Crazyswarm2 server. Ctrl-C stops both.
# Run it in the container ("make sim" on the host). Then fly from a second terminal ("make flight").
#   SITL_MODEL=cf21B_500 make sim   # Crazyflie 2.1 Brushless instead of the standard 2.x
set -eo pipefail  # no -u: ROS setup.bash reads unset variables
cd "$(dirname "$0")/.."
source /opt/ros/$ROS_DISTRO/setup.bash

# A second simulator would kill the first one's firmware (the CrazySim launcher runs "pkill -x cf2").
if pgrep -f crazysim.py >/dev/null; then
  echo "[sim] a simulator is already running (make sim in another terminal?). Stop it with Ctrl-C first." >&2
  exit 1
fi

LAUNCH=$CRAZYSIM_DIR/tools/crazyflie-simulation/simulator_files/mujoco/launch/sitl_singleagent.sh
# Without a display there is no 3D viewer: CRAZYSIM_VIS='' drops --vis (infra/docker/crazysim-patches/0002).
[ -n "${DISPLAY:-}" ] || export CRAZYSIM_VIS=

trap 'kill 0' EXIT  # on exit (Ctrl-C, error) stop everything this script started
bash "$LAUNCH" -m "${SITL_MODEL:-cf2x_L250}" --sensor-noise --ground-effect &
if [ "${1:-}" = --no-server ]; then
  # src/basic_flight.py talks to the drone directly; a second client (the server) would block it.
  echo "[sim] simulator only, no Crazyswarm2 server: fly with make flight-sim"
  wait
  exit
fi
sleep 5             # let the SITL firmware boot and MuJoCo open
echo "[sim] simulator started; starting the Crazyswarm2 server (wait for 'fully connected')"
# Crazyswarm2's own launch file: our YAML, cflib backend, no motion-capture node, no joystick.
ros2 launch crazyflie launch.py crazyflies_yaml_file:=$PWD/config/crazyflie_sim.yaml \
  backend:=cflib mocap:=False teleop:=False
