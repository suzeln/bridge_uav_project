#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MISSION_DIR="$PROJECT_ROOT/missions/waypoints"
WAYPOINT_CSV="$MISSION_DIR/bridge_scan_waypoints.csv"
MISSION_FILE="$MISSION_DIR/bridge_scan_qgc.waypoints"

echo "Auto mission helper"
echo "Mission directory: $MISSION_DIR"
echo
echo "Recommended workflow:"
echo "1. Generate baseline bridge scan waypoints"
python3 "$PROJECT_ROOT/scripts/generate_scan_pattern.py"
echo
echo "2. Export the waypoint CSV to a QGroundControl mission file"
python3 "$PROJECT_ROOT/scripts/export_px4_mission.py"
echo
echo "3. Dry-run the MAVROS upload path for fast debugging"
python3 "$PROJECT_ROOT/scripts/upload_csv_mission.py" --dry-run
echo
echo "4. Load the mission file in QGroundControl"
echo "   Mission file: $MISSION_FILE"
echo
echo "5. Or upload directly through MAVROS once the stack is running"
echo "   python3 $PROJECT_ROOT/scripts/upload_csv_mission.py --clear-first"
echo
echo "6. Switch PX4 to Mission mode for repeatable bridge scans"
echo
echo "Waypoint CSV: $WAYPOINT_CSV"
