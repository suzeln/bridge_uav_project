#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "Step 1: generate baseline bridge scan waypoints"
python3 "$PROJECT_ROOT/scripts/generate_scan_pattern.py"
echo

echo "Step 2: export a readable QGC mission artifact"
python3 "$PROJECT_ROOT/scripts/export_px4_mission.py"
echo

echo "Step 3: dry-run the MAVROS upload path"
python3 "$PROJECT_ROOT/scripts/upload_csv_mission.py" --dry-run
echo

echo "Demo complete."
echo "If the preview looks correct, the next real test is:"
echo "python3 $PROJECT_ROOT/scripts/upload_csv_mission.py --clear-first"
