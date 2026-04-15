#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOCAL_ROS_WS="${LOCAL_ROS_WS:-$PROJECT_ROOT/ros_ws}"
FAST_LIO_DIR="${FAST_LIO_DIR:-$HOME/fast_lio}"
FAST_LIO_SETUP_DEFAULT="$FAST_LIO_DIR/devel/setup.bash"
if [[ -f "$LOCAL_ROS_WS/devel/setup.bash" ]]; then
  FAST_LIO_SETUP_DEFAULT="$LOCAL_ROS_WS/devel/setup.bash"
fi
FAST_LIO_SETUP="${FAST_LIO_SETUP:-$FAST_LIO_SETUP_DEFAULT}"
CONFIG_FILE="${CONFIG_FILE:-$PROJECT_ROOT/config/fast_lio/mid360_bridge.yaml}"
RVIZ="${RVIZ:-true}"

if [[ ! -f "$FAST_LIO_SETUP" ]]; then
  echo "FAST-LIO setup.bash not found: $FAST_LIO_SETUP" >&2
  exit 1
fi

if [[ ! -f "$CONFIG_FILE" ]]; then
  echo "FAST-LIO config file not found: $CONFIG_FILE" >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
source "$FAST_LIO_SETUP"

echo "Starting bridge-specific FAST-LIO2 mapping"
echo "FAST_LIO_SETUP: $FAST_LIO_SETUP"
echo "CONFIG_FILE: $CONFIG_FILE"
echo "Expected lidar topic: /livox/lidar2"
echo "Expected IMU topic: /livox/imu"
echo "Tip: build the local package first if you want to modify FAST_LIO source inside bridge_uav_project"

exec roslaunch "$PROJECT_ROOT/launch/fastlio_bridge.launch" config:="$CONFIG_FILE" rviz:="$RVIZ"
