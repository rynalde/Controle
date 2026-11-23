#!/bin/bash
# Used as ENTRYPOINT and sourced from ~/.bashrc (then $# is 0 and nothing is exec'd).
source /opt/ros/${ROS_DISTRO}/setup.bash
[ -f /workspace/ros2_ws/install/setup.bash ] && source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=${CF_BINDINGS_DIR}/build:/workspace:${PYTHONPATH}

# Keep ROS 2 traffic on this machine (set LCP_LOCALHOST=1, e.g. in the ci service).
if [ "${LCP_LOCALHOST:-0}" = 1 ]; then
  if [ "${ROS_DISTRO}" = humble ]; then export ROS_LOCALHOST_ONLY=1
  else export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; fi
fi

if [ $# -gt 0 ]; then exec "$@"; fi
