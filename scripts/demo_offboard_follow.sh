#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "Step 1: generate baseline bridge scan waypoints"
/usr/bin/python3 "$PROJECT_ROOT/scripts/generate_scan_pattern.py"
echo

echo "Step 2: preview the first 5 bridge scan waypoints"
/usr/bin/python3 "$PROJECT_ROOT/scripts/offboard_follow_csv.py" --preview-only --max-waypoints 5
echo

echo "Step 3: ready for a live 5-waypoint offboard test"
echo "Run this when PX4 + MAVROS + Gazebo are already up:"
echo "/usr/bin/python3 $PROJECT_ROOT/scripts/offboard_follow_csv.py --auto-arm --use-bridge-takeoff --takeoff-z 13.0 --land-on-bridge --landing-x 0.0 --landing-y 0.0 --landing-z 10.5 --max-waypoints 5 --cruise-speed 0.8 --acceptance-radius 1.0"
