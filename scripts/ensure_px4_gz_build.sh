#!/usr/bin/env bash
# Make sure PX4 SITL is built with its Gazebo bridge and plugins.
# A build configured without ROS/Gazebo on the path (for example an old CI
# cache) has no gz_bridge; detect that by the missing gz_env.sh and rebuild.
set -eo pipefail
PX4_DIR="${1:-${PX4_DIR:-$HOME/PX4-Autopilot}}"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
BUILD="$PX4_DIR/build/px4_sitl_default"
if [[ -x "$BUILD/bin/px4" && -f "$BUILD/rootfs/gz_env.sh" ]]; then
  echo "PX4 SITL with Gazebo support present"
  exit 0
fi
echo "Building PX4 SITL with Gazebo support"
rm -rf "$BUILD"
(cd "$PX4_DIR" && DONT_RUN=1 make px4_sitl)
test -f "$BUILD/rootfs/gz_env.sh"
