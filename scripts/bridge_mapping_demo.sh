#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4_Firmware}"
CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
MID360_SCRIPT_DIR="${MID360_SCRIPT_DIR:-$CATKIN_WS/src/Mid360_imu_sim/script}"
FAST_LIO_DIR="${FAST_LIO_DIR:-$HOME/fast_lio}"

OFFBOARD_CMD="/usr/bin/python3 $PROJECT_ROOT/scripts/offboard_follow_csv.py --auto-arm --use-bridge-takeoff --takeoff-z 0.8 --land-on-bridge --landing-x 0.0 --landing-y 0.0 --landing-z 0.0 --max-waypoints 10 --cruise-speed 0.5 --acceptance-radius 0.8"

print_help() {
  cat <<EOF
Bridge mapping demo helper

Usage:
  $(basename "$0") plan
  $(basename "$0") build-fastlio
  $(basename "$0") sim
  $(basename "$0") mapping
  $(basename "$0") flight
  $(basename "$0") checklist
  $(basename "$0") legacy-converter

Commands:
  plan       Generate or refresh the waypoint CSV and preview the first 5 points.
  build-fastlio  Build the local FAST_LIO package inside bridge_uav_project/ros_ws.
  sim        Start Gazebo + PX4 + MAVROS using the fast bridge world.
  mapping    Start bridge-specific Fast-LIO2 using raw /livox/lidar2 and /livox/imu.
  flight     Start the 5-waypoint offboard bridge scan demo.
  checklist  Print the recommended terminal-by-terminal experiment order.
  legacy-converter  Start the old pointcloud2livox bridge for comparison only.
EOF
}

run_plan() {
  echo "Generating bridge scan waypoints..."
  /usr/bin/python3 "$PROJECT_ROOT/scripts/generate_scan_pattern.py"
  echo
  echo "Previewing the first 10 waypoints for the left-side bridge profile demo..."
  /usr/bin/python3 "$PROJECT_ROOT/scripts/offboard_follow_csv.py" --preview-only --max-waypoints 10
}

run_build_fastlio() {
  echo "Building local FAST_LIO package..."
  exec bash "$PROJECT_ROOT/scripts/build_local_fastlio.sh"
}

run_sim() {
  echo "Starting Gazebo + PX4 + MAVROS..."
  exec bash "$PROJECT_ROOT/scripts/start_sim.sh"
}

run_converter() {
  echo "Starting Mid360 point cloud conversion..."
  cd "$MID360_SCRIPT_DIR"
  exec /usr/bin/python3 pointcloud2livox.py
}

run_mapping() {
  echo "Starting bridge-specific Fast-LIO2 mapping..."
  exec bash "$PROJECT_ROOT/scripts/start_fastlio_bridge.sh"
}

run_flight() {
  echo "Starting 10-waypoint offboard bridge-side scan demo..."
  exec bash -lc "$OFFBOARD_CMD"
}

run_checklist() {
  cat <<EOF
Recommended terminal layout for the first automatic mapping demo:

Terminal 1:
  $(basename "$0") build-fastlio

Terminal 2:
  $(basename "$0") sim

Terminal 3:
  $(basename "$0") mapping

Terminal 4:
  $(basename "$0") flight

Terminal 5:
  Optional topic inspection or RViz-only debugging

Suggested validation after each stage:
  1. rosnode list
  2. rostopic echo /iris_0/mavros/state -n 1
  3. rostopic echo /livox/lidar2 -n 1
  4. rostopic echo /livox/imu -n 1
  5. Check Fast-LIO2 map growth in RViz

The offboard demo currently runs 10 waypoints from the dedicated left-side
bridge profile, dips below the deck edge to observe the bridge side, and then
returns to the bridge deck landing point at the end.
EOF
}

case "${1:-help}" in
  plan)
    run_plan
    ;;
  build-fastlio)
    run_build_fastlio
    ;;
  sim)
    run_sim
    ;;
  legacy-converter)
    run_converter
    ;;
  mapping)
    run_mapping
    ;;
  flight)
    run_flight
    ;;
  checklist)
    run_checklist
    ;;
  help|--help|-h)
    print_help
    ;;
  *)
    echo "Unknown command: $1" >&2
    print_help
    exit 1
    ;;
esac
