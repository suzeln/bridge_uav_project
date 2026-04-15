#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_WS="${ROS_WS:-$PROJECT_ROOT/ros_ws}"
ROS_SRC="$ROS_WS/src"
FAST_LIO_PKG_DIR="${FAST_LIO_PKG_DIR:-$ROS_SRC/FAST_LIO}"
LIVOX_DRIVER_PKG_DIR="${LIVOX_DRIVER_PKG_DIR:-$ROS_SRC/livox_ros_driver2}"

if [[ ! -d "$FAST_LIO_PKG_DIR" ]]; then
  echo "Local FAST_LIO package not found: $FAST_LIO_PKG_DIR" >&2
  exit 1
fi

if [[ ! -d "$LIVOX_DRIVER_PKG_DIR" ]]; then
  echo "Local livox_ros_driver2 package not found: $LIVOX_DRIVER_PKG_DIR" >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash

mkdir -p "$ROS_SRC"

if [[ ! -f "$ROS_SRC/CMakeLists.txt" ]]; then
  echo "Initializing catkin workspace at $ROS_WS"
  catkin_init_workspace "$ROS_SRC"
fi

# livox_ros_driver2 switches between ROS1 and ROS2 package files.
# Force the local project copy into ROS1 mode before building.
if [[ -f "$LIVOX_DRIVER_PKG_DIR/package_ROS1.xml" ]]; then
  cp "$LIVOX_DRIVER_PKG_DIR/package_ROS1.xml" "$LIVOX_DRIVER_PKG_DIR/package.xml"
fi

echo "Building local livox_ros_driver2 and FAST_LIO packages in $ROS_WS"
cd "$ROS_WS"
catkin_make -DROS_EDITION=ROS1 --pkg livox_ros_driver2 fast_lio

# FAST_LIO writes runtime logs and optional PCD exports under ROOT_DIR.
# Create those directories in the local project copy so the node does not
# fail when the source tree is leaner than the original upstream checkout.
mkdir -p "$FAST_LIO_PKG_DIR/Log" "$FAST_LIO_PKG_DIR/PCD"

echo
echo "Build finished."
echo "Local setup file: $ROS_WS/devel/setup.bash"
echo "Local FAST_LIO source: $FAST_LIO_PKG_DIR"
echo "Local livox_ros_driver2 source: $LIVOX_DRIVER_PKG_DIR"
