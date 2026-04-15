#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4_Firmware}"
BUILD_DIR="${BUILD_DIR:-$PX4_DIR/build/px4_sitl_default}"
LAUNCH_FILE="${LAUNCH_FILE:-$PX4_DIR/launch/bridge_scan.launch}"
WORLD_FILE="${WORLD_FILE:-$PROJECT_ROOT/worlds/bridge_inspection_fast.world}"

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 directory not found: $PX4_DIR"
  exit 1
fi

if [[ ! -f "$WORLD_FILE" ]]; then
  echo "World file not found: $WORLD_FILE"
  exit 1
fi

if [[ ! -f "$LAUNCH_FILE" ]]; then
  echo "Launch file not found: $LAUNCH_FILE"
  exit 1
fi

source "$PX4_DIR/Tools/setup_gazebo.bash" "$PX4_DIR" "$BUILD_DIR"
# Prepend the project paths so our local bridge_model overrides the PX4 copy.
export GAZEBO_MODEL_PATH="$PROJECT_ROOT/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_RESOURCE_PATH="$PROJECT_ROOT/worlds:${GAZEBO_RESOURCE_PATH:-}"

echo "Using project root: $PROJECT_ROOT"
echo "Using PX4 dir: $PX4_DIR"
echo "Launch file: $LAUNCH_FILE"
echo "World: $WORLD_FILE"
echo "GAZEBO_MODEL_PATH: $GAZEBO_MODEL_PATH"
echo "Tip: set WORLD_FILE to switch back to another world, for example bridge_inspection.world"

exec roslaunch px4 bridge_scan.launch world:="$WORLD_FILE"
