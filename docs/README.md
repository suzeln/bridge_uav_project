# bridge_uav_project

This workspace keeps bridge inspection simulation assets separate from the PX4 codebase.

## Structure

- `models/bridge_model`: your bridge STL and Gazebo model wrapper
- `models/lidar_uav`: a portable copy of the lidar UAV model definition
- `worlds/bridge_inspection.world`: bridge scanning world
- `missions/waypoints`: exported mission files
- `missions/scan_patterns`: path generation configs or notebooks
- `scripts/start_sim.sh`: starts PX4 SITL with project-local Gazebo paths
- `scripts/spawn_bridge.sh`: helper for manual bridge spawning
- `scripts/auto_mission.sh`: generates baseline waypoints and exports a mission file
- `scripts/generate_scan_pattern.py`: step 1, rule-based bridge scan waypoint generator
- `scripts/evaluate_coverage.py`: step 2, reconstruction coverage evaluator
- `scripts/export_px4_mission.py`: converts waypoint CSV into a QGC mission file
- `scripts/upload_csv_mission.py`: uploads local-frame mission items through MAVROS
- `scripts/demo_mission_pipeline.sh`: fast end-to-end dry-run demo for debugging
- `scripts/offboard_follow_csv.py`: follows local CSV waypoints through MAVROS offboard control
- `scripts/demo_offboard_follow.sh`: preview-first demo for local offboard flight tests
- `scripts/bridge_mapping_demo.sh`: helper entrypoint for the first automatic Fast-LIO2 bridge mapping demo
- `ros_ws`: reserved for MAVROS, ROS1/ROS2, point cloud processing
- `logs`: run logs and rosbag exports
- `docs/SCAN_MODULE_PLAN.md`: detailed research and implementation plan for steps 1 and 2
- `missions/scan_patterns/bridge_scan_config.yaml`: baseline scan parameter template

## Notes

- `models/lidar_uav/model.sdf` still depends on PX4-provided Gazebo submodels such as `iris`, `Mid360`, `stereo_camera`, and `imu_gazebo`.
- `scripts/start_sim.sh` appends this project to `GAZEBO_MODEL_PATH` and `GAZEBO_RESOURCE_PATH`, while still relying on PX4's Gazebo setup.
- The bridge mesh path has been converted to `model://bridge_model/meshes/bridge.stl`, so the project is portable across machines.
- The current planning pipeline is intentionally split into:
  step 1 for deterministic baseline waypoint generation and
  step 2 for map-quality evaluation from reconstructed point clouds.
- The exported QGC mission is a readable baseline artifact. If you want direct
  PX4 upload through MAVROS later, this script can be extended into ROS mission
  item messages without changing the planning logic.
- `upload_csv_mission.py` already implements the first direct MAVROS upload
  path and supports a `--dry-run` mode so CSV parsing and mission formatting can
  be debugged before the full simulation stack is launched.
- For bridge scanning in Gazebo local coordinates, `offboard_follow_csv.py` is
  the recommended execution path because PX4 mission mode does not support local
  frame waypoint missions.
- `bridge_mapping_demo.sh` collects the current recommended commands for:
  simulation startup, Mid360 point cloud conversion, Fast-LIO2 mapping, and the
  5-waypoint offboard bridge scan demo.
