#!/usr/bin/env bash
# Version I: Version H plus a live RViz viewport-parameter feed and a separate
# low-resolution VTK view rendered only from those parameters.  The H camera/
# button windows, xyzr target GUI, IK service and telemetry are retained.
# There is no joint-state slider GUI, no Gazebo and no hardware command.
# The display runs on its own ROS domain by default (87), next to the mg400_ws
# simulation (domain 0) and Versions A/B/C/D/E/F/G/H (79/80/82/81/83/84/85/86).
# Override with ROS_DOMAIN_ID if needed.
set -eo pipefail
here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source /opt/ros/jazzy/setup.bash
if [ ! -f "$here/ws/install/setup.bash" ]; then
  echo "Not built yet. Run $here/build.sh once, then retry." >&2
  exit 1
fi
source "$here/ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
exec ros2 launch mg400_bringup display_camera.launch.py "$@"
