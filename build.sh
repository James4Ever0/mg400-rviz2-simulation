#!/usr/bin/env bash
# Build this version's workspace.
set -eo pipefail
here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source /opt/ros/jazzy/setup.bash
# avoid conda's Python, which breaks ament's FindPython3
export PATH=/opt/ros/jazzy/bin:/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin
unset CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV CONDA_PYTHON_EXE
cd "$here/ws"
colcon build \
  --packages-select mg400_common mg400_msgs mg400_description mg400_interface \
                    mg400_flange_ik mg400_plugin_base mg400_plugin mg400_node \
                    mg400_rviz_view mg400_bringup \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 "$@"
