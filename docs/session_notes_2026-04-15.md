# Bridge UAV Project Session Notes

**Date:** 2026-04-15  
**Project:** Bridge inspection UAV simulation and 3D reconstruction  
**Workspace:** `~/bridge_uav_project`

## Session Goal

Build a cleaner and more research-oriented simulation workflow for bridge scanning with:

- PX4 SITL
- Gazebo Classic
- lidar-equipped UAV
- bridge STL model
- Fast-LIO2 mapping pipeline
- future autonomous path planning and reconstruction evaluation

The short-term engineering goal during this session was to separate the experiment assets from the PX4 codebase, improve Gazebo performance, and begin testing autonomous flight with local CSV waypoints.

## Initial Context

The project originally depended on files scattered across:

- `~/PX4_Firmware`
- `~/catkin_ws`
- `~/fast_lio`
- `~/XTDrone`

The original workflow included:

- launching PX4 + Gazebo bridge simulation
- converting simulated point clouds for Mid360
- running Fast-LIO2 mapping
- controlling the UAV through XTDrone keyboard control

The research direction was clarified as:

- bridge 3D reconstruction using a lidar UAV
- eventual autonomous bridge scanning
- path planning oriented toward reconstruction quality rather than only manual flight

## Main Decisions Made

### 1. Create an Independent Experiment Workspace

A dedicated workspace was created:

- `~/bridge_uav_project`

This workspace now contains:

- `models/`
- `worlds/`
- `missions/`
- `scripts/`
- `logs/`
- `docs/`
- `ros_ws/`

The purpose is to keep bridge scanning experiments modular and independent from the PX4 source tree.

### 2. Reuse PX4 Assets but Override Them Locally

Bridge and UAV assets were copied or wrapped into the new workspace:

- `models/bridge_model`
- `models/lidar_uav`
- `worlds/bridge_inspection.world`

At first, Gazebo was still loading the PX4 copy of `bridge_model` because `GAZEBO_MODEL_PATH` gave PX4 higher priority. This was later corrected in `start_sim.sh` by prepending:

- `~/bridge_uav_project/models`
- `~/bridge_uav_project/worlds`

This fix was important because earlier performance optimizations were not taking effect until the local model path was preferred.

### 3. Research Direction Was Refined

The project focus shifted from simple manual scanning toward:

- rule-based baseline scan planning
- reconstruction quality evaluation
- future adaptive scanning based on map completeness

The recommended long-term control strategy became:

- use local-coordinate Offboard control for bridge scanning
- do not rely on PX4 Mission mode for local-frame scan routes

This was because PX4 mission mode rejected local-frame missions, while bridge scanning in Gazebo naturally uses local coordinates.

## Files Added or Updated

### Workspace and Models

- `models/bridge_model/model.sdf`
- `models/bridge_model/model.config`
- `models/bridge_model/meshes/bridge.stl`
- `models/lidar_uav/model.sdf`
- `models/lidar_uav/model.config`

### Worlds

- `worlds/bridge_inspection.world`
- `worlds/bridge_inspection_fast.world`

### Scripts

- `scripts/start_sim.sh`
- `scripts/spawn_bridge.sh`
- `scripts/auto_mission.sh`
- `scripts/generate_scan_pattern.py`
- `scripts/evaluate_coverage.py`
- `scripts/export_px4_mission.py`
- `scripts/upload_csv_mission.py`
- `scripts/offboard_follow_csv.py`
- `scripts/demo_mission_pipeline.sh`
- `scripts/demo_offboard_follow.sh`

### Documentation

- `docs/README.md`
- `docs/SCAN_MODULE_PLAN.md`

## What Was Implemented

### A. Baseline Scan Planning

Implemented:

- a bridge scan configuration file
- a rule-based serpentine waypoint generator
- CSV export for local waypoint routes

Key file:

- `scripts/generate_scan_pattern.py`

This generator creates deterministic local scan paths based on:

- bridge size
- scan offset
- layer count
- waypoint spacing
- left/right side route selection

### B. Coverage Evaluation Skeleton

Implemented:

- a simple voxel-based reconstruction coverage evaluator

Key file:

- `scripts/evaluate_coverage.py`

This was designed as the foundation for later map completeness analysis and adaptive replanning.

### C. Mission Export and Upload Attempt

Implemented:

- CSV to QGroundControl mission export
- CSV to MAVROS mission upload script

Key files:

- `scripts/export_px4_mission.py`
- `scripts/upload_csv_mission.py`

Result:

- MAVROS mission services were reachable
- mission clear succeeded
- mission upload failed

Reason:

- PX4 mission mode does not support the local-frame mission items used by the bridge scan planner

Conclusion:

- local bridge scan execution should use Offboard local setpoints instead of Mission mode

### D. Offboard CSV Follower

Implemented:

- `scripts/offboard_follow_csv.py`

Capabilities added during the session:

- load local waypoint CSV
- publish local setpoints to MAVROS
- request OFFBOARD mode
- optionally arm automatically
- follow only part of the route
- approximate cruise speed by splitting long segments
- support bridge-deck takeoff phase
- support returning to bridge-deck landing point
- support short debugging flights with only a few waypoints

Important parameters now available:

- `--max-waypoints`
- `--start-index`
- `--cruise-speed`
- `--use-bridge-takeoff`
- `--takeoff-z`
- `--land-on-bridge`
- `--landing-x`
- `--landing-y`
- `--landing-z`

## Major Problems Encountered

### 1. ROS Master / MAVROS Connection Problems

Observed errors included:

- `Unable to communicate with master!`
- `Connection refused`
- `Unable to register with master node`

These came from:

- ROS master not running
- launch sessions not staying alive
- running scripts in terminals without a valid ROS environment

This was resolved by making sure:

- Gazebo + PX4 + MAVROS stayed alive
- `rosnode list` worked
- `/iris_0/mavros/state` showed `connected: True`

### 2. PX4 Mission Upload Failure

Observed behavior:

- mission clear succeeded
- mission push failed with only one waypoint transferred

Cause:

- PX4 rejected local-frame mission items

Resolution:

- stop relying on mission upload for bridge-local scan execution
- move to Offboard local setpoint control

### 3. Extremely Low Gazebo Real Time Factor

Observed:

- `Real Time Factor = 0.06`

Cause:

- the bridge model was too expensive
- collision originally used the full STL mesh
- Gazebo was also still loading PX4's original bridge model instead of the optimized local copy

### 4. Offboard Vehicle Not Moving as Expected

Observed:

- UAV stayed in place or moved extremely slowly
- first target points were too far from the spawn position
- route debugging was difficult with a far-away first scan point

Resolution steps:

- add partial-route execution
- add cruise-speed segmentation
- move UAV spawn to bridge deck area
- add bridge takeoff and return-to-deck logic

## Performance Optimization Work

### Bridge Model Simplification

The bridge model was changed from:

- full STL for both `visual` and `collision`

to:

- full STL only for `visual`
- simplified collision proxy using:
  - one deck box
  - two abutment boxes
  - one central cylinder

Key file:

- `models/bridge_model/model.sdf`

### Fast World Added

A lightweight world was created:

- `worlds/bridge_inspection_fast.world`

This world removes unnecessary burden by:

- keeping only `sun`
- keeping only `ground_plane`
- removing wind plugin
- removing asphalt plane
- using a lighter scene for control and planning tests

### Model Path Priority Fixed

The simulation startup script was updated so the local project models override PX4 defaults.

Key file:

- `scripts/start_sim.sh`

### Final Performance Result

After path-priority correction and model simplification:

- Gazebo `Real Time Factor` improved from about `0.06` to about `0.86`

This was a major milestone because it moved the project from an unstable simulation state to a usable experimental state.

## Launch and Flight Behavior Adjustments

### Start Script

The startup script now defaults to:

- `bridge_inspection_fast.world`

Key file:

- `scripts/start_sim.sh`

### UAV Spawn Position

The UAV spawn location in:

- `~/PX4_Firmware/launch/bridge_scan.launch`

was changed from a far-away point to a bridge-deck-friendly test position:

- `x = 0`
- `y = 0`
- `z = 10.5`

This reduces the initial route distance and makes Offboard debugging more practical.

### Offboard Takeoff and Landing Behavior

The Offboard follower now supports:

- vertical climb from bridge deck before lateral scan motion
- return to a specified bridge-deck landing point after route completion

This is not yet a full PX4 landing-mode integration, but it gives a practical and repeatable bridge-deck start/end behavior inside the simulation.

## Important Observations During Testing

### OFFBOARD Mode Was Eventually Reached

Later tests showed:

- `connected: True`
- `armed: True`
- `mode: "OFFBOARD"`

So the main control link was confirmed to be functional.

### Vehicle Movement Was Still Slow

Even after OFFBOARD became active, the UAV moved slowly toward target points.

Likely reasons:

- position-setpoint control depends on PX4 internal controller dynamics
- the first scan points were still not ideal for debugging
- acceptance thresholds and route structure were still more suitable for a full scan than for a short validation test

This motivated:

- short route slicing
- speed shaping through intermediate setpoints
- bridge-deck takeoff workflow

## Current Project State

At the end of this session, the project has:

- an independent bridge experiment workspace
- reproducible scan waypoint generation
- a coverage evaluation baseline
- improved Gazebo performance
- an Offboard local-flight execution path
- short-route testing support
- bridge-deck start/end support

The simulation is now in a much better state for:

- verifying local autonomous flight
- reconnecting Fast-LIO2
- testing bridge scan patterns
- comparing scan quality under different trajectories

## Recommended Next Steps

### 1. Validate Short Offboard Route End-to-End

Recommended command pattern:

```bash
/usr/bin/python3 ~/bridge_uav_project/scripts/offboard_follow_csv.py \
  --auto-arm \
  --use-bridge-takeoff \
  --takeoff-z 13.0 \
  --land-on-bridge \
  --landing-x 0.0 \
  --landing-y 0.0 \
  --landing-z 10.5 \
  --max-waypoints 3 \
  --cruise-speed 0.8 \
  --acceptance-radius 1.0
```

### 2. Add an Even Safer Debug Route

Recommended engineering improvement:

- generate a tiny bridge-deck-local debug route near the spawn point
- verify motion before using the full scan plan

### 3. Reconnect the Mapping Pipeline Gradually

Suggested sequence:

1. Gazebo + PX4 + MAVROS
2. Offboard short-route test
3. pointcloud conversion
4. Fast-LIO2
5. full scan experiment

### 4. Move Toward Research Experiments

Once the control stack is stable, begin comparing:

- one-side vs two-side scans
- sparse vs dense lane spacing
- different scan heights
- reconstruction coverage under different paths

## Summary

This session converted the project from a manually managed, performance-limited simulation into a much more organized bridge-scanning research workspace.

The most important achievements were:

- creating `bridge_uav_project`
- improving Gazebo RTF from `0.06` to `0.86`
- proving that local-frame bridge scanning should use Offboard rather than PX4 mission upload
- building the first usable autonomous local waypoint execution path

The project is now ready for controlled short-route Offboard testing and staged reintegration of Fast-LIO2.

## Session Extension: Mapping Reintegration and Drift Diagnosis

Later in the same session, the work moved from short-route Offboard validation
into the first integrated mapping baseline:

- Offboard autonomous flight
- raw simulated Livox lidar and IMU topics
- local Fast-LIO2 bridge mapping
- short 5-waypoint bridge scan demo

This phase exposed the main SLAM-related issues of the project.

## Additional Files Added or Updated

### Local FAST-LIO2 Integration

- `ros_ws/src/FAST_LIO`
- `ros_ws/src/livox_ros_driver2`
- `config/fast_lio/mid360_bridge.yaml`
- `launch/fastlio_bridge.launch`
- `scripts/start_fastlio_bridge.sh`
- `scripts/build_local_fastlio.sh`
- `scripts/bridge_mapping_demo.sh`
- `docs/fastlio_bridge_analysis_2026-04-15.md`

### Bridge Model Refinement for Mapping

- `models/bridge_model/model.sdf`

The bridge collision model was expanded again to reintroduce lightweight rail
and girder proxies, because lidar observability depends mainly on collision
geometry in Gazebo, not only on the visual mesh.

## Additional Workflow Changes

### 1. Fast-LIO2 Was Reconnected into the New Workspace

The bridge workspace no longer depends only on an external launch path. A local
ROS workspace was created under:

- `~/bridge_uav_project/ros_ws`

This allows later algorithm modification directly inside the project instead of
editing only the external `~/fast_lio` copy.

### 2. The Mapping Demo Was Unified

A new orchestration script was added:

- `scripts/bridge_mapping_demo.sh`

This script organizes the bridge mapping baseline into stages such as:

- `plan`
- `build-fastlio`
- `sim`
- `mapping`
- `flight`
- `checklist`
- `legacy-converter`

It also standardized the first autonomous mapping baseline to a 5-waypoint demo
instead of immediately running the full scan route.

### 3. The Default Mapping Path Changed

The recommended bridge mapping baseline was changed from the old conversion
pipeline to the raw simulated topics:

- lidar: `/livox/lidar2`
- imu: `/livox/imu`

The old `pointcloud2livox.py` path was kept only as a legacy comparison route,
because it was suspected of altering Livox timing fields in a way that harmed
Fast-LIO2 stability.

## Main FAST-LIO2 Problems Observed

### 1. Static Drift on the Bridge Deck

Even when the UAV stayed still on the bridge deck, the reconstructed map drifted
inside RViz. This indicated that the major movement was coming from SLAM
odometry drift rather than from actual UAV motion.

### 2. Severe Degradation Above the Bridge

When the UAV rose above the bridge deck, the lidar often observed too little
useful structure. After descending again, the reconstructed map could become
heavily misaligned.

### 3. Early FAST-LIO2 Runtime Crash

The local copied Fast-LIO2 process initially crashed with:

- `exit code -11`
- missing `FAST_LIO/Log` path warning

This was traced to runtime logging inside `laserMapping.cpp`. If the `Log`
directory did not exist and runtime position logging remained enabled, the code
could attempt to write through a null file pointer.

### 4. Missing Effective Points

Several warning patterns appeared during testing:

- `No Effective Points!`
- `No point, skip this scan!`
- `VoxelGrid::applyFilter ... Integer indices would overflow`

These pointed to a preprocessing mismatch between Fast-LIO2 and the simulated
Livox data stream.

## Root-Cause Analysis Performed

The session identified several likely causes behind the mapping instability.

### 1. Over-simplified bridge collision geometry

When collision was simplified too aggressively, bridge rails disappeared from
the lidar-observable scene. This removed useful vertical features and made scan
registration much weaker.

### 2. Wrong or ineffective simulation config in earlier launch paths

The older external launch path did not reliably use the intended simulation
configuration. This made topic alignment and parameter tuning less trustworthy.

### 3. Livox preprocessing in Fast-LIO2 was too strict for the simulator

The original Livox preprocessing path expected line and tag patterns closer to
real hardware packets. The simulator output did not always satisfy those
assumptions, so many points were discarded before mapping.

### 4. Bridge-deck geometry is partly degenerate

On the deck itself, the environment contains large planar regions and sometimes
too few stable vertical constraints. This makes `x/y/yaw` estimation fragile,
especially when IMU noise is present.

### 5. IMU noise likely becomes dominant when lidar constraints are weak

Once geometric constraints become weak, the estimator is more vulnerable to
slow drift driven by IMU noise and bias integration.

## FAST-LIO2 Fixes Applied During the Session

### Runtime and file-path safety fixes

- `runtime_pos_log_enable` was disabled in the bridge launch file
- `pcd_save_en` was disabled for the bridge config
- `build_local_fastlio.sh` was updated to create:
  - `FAST_LIO/Log`
  - `FAST_LIO/PCD`

These changes were meant to prevent local runtime crashes and path-related
failures.

### Bridge-specific bridge mapping config

The bridge-specific config now includes the corrected simulated topics:

- `lid_topic: /livox/lidar2`
- `imu_topic: /livox/imu`

It also uses a `scan_line` setting aligned with the current Mid360 simulation
baseline and disables unnecessary PCD saving for early experiments.

### Local preprocessing changes for simulated Livox data

The copied local `FAST_LIO` source was modified so the Livox preprocessing path
became more tolerant of simulated data:

- optional ignoring of strict Livox `line/tag` filtering
- finite-value checks
- range rejection for obviously invalid points
- launch parameters added for:
  - `preprocess/ignore_tag_line_filter`
  - `preprocess/max_valid_range`

This was done to prevent the simulator from losing nearly all points before the
registration stage.

## Additional Flight and Mapping Milestones

### 1. The UAV completed a short autonomous bridge scan

The UAV was able to:

- take off from the bridge deck
- follow a short local Offboard route
- return to the bridge deck

This confirmed that the autonomous control baseline was usable enough to support
mapping experiments.

### 2. The bridge became observable again

After the bridge collision model was refined and the raw lidar topics were used,
the lidar could again observe bridge structure rather than only producing an
almost empty mapping result.

### 3. Raw topic health was verified

The following checks were successful:

- `/livox/lidar2` published at about `10 Hz`
- `/livox/imu` published valid IMU messages

This showed that the raw sensor topics themselves were alive and reasonably
stable.

## Current Open Problem at the End of the Session

At the end of the session, the main unresolved issue is:

- Fast-LIO2 still drifts even when the UAV is stationary on the bridge deck

This means the system has moved past the earlier "no map" and "process crash"
stage, but the quality of the map is still not good enough for serious bridge
reconstruction experiments.

The most likely current explanation is a combination of:

- bridge-deck geometric degeneracy
- insufficient vertical constraints
- IMU noise influence
- weak observability when the UAV moves above the bridge

## Recommended Next Steps After This Session

### 1. Separate SLAM drift from actual vehicle motion

Compare:

- `/iris_0/mavros/local_position/pose`
- Fast-LIO odometry topic

If MAVROS pose stays nearly fixed while Fast-LIO odometry moves, then the drift
can be isolated as a SLAM issue rather than a flight-control issue.

### 2. Add temporary vertical landmarks for diagnosis

A good next diagnostic step is to add several lightweight vertical objects near
the bridge deck, so the lidar always sees stronger 3D geometry during static
and short-flight tests.

### 3. Reduce IMU noise for a debug baseline

Tune the Gazebo IMU model to a lower-noise baseline in order to determine how
much of the drift comes from IMU quality versus lidar geometry.

### 4. Tune bridge-specific FAST-LIO parameters

Bridge-specific tuning should begin with:

- `acc_cov`
- `gyr_cov`
- `b_acc_cov`
- `b_gyr_cov`
- `det_range`

### 5. Keep using short flights before full scan routes

Continue testing with very short routes first, then expand only after the
static-drift problem is under control.

## End-of-Day Status

By the end of the day, the project had advanced to this state:

- independent bridge experiment workspace exists
- Gazebo performance has been stabilized
- autonomous Offboard short-route bridge flight works
- UAV can take off from and return to the bridge deck
- local Fast-LIO2 source code is now part of the project
- raw simulated Livox lidar and IMU topics are being used directly
- bridge geometry is again visible to the lidar
- the remaining main blocker is static SLAM drift and weak map stability

This is a meaningful milestone because the project is no longer blocked by
basic environment setup. The main challenge has now shifted to SLAM quality and
bridge-scene observability, which is a much more research-relevant stage.

## Session Extension: 2026-04-17 Bridge Alignment and Side-Scan Refinement

Work on 2026-04-17 focused on aligning the bridge model with the world frame,
rebuilding the side-scan route so it followed the visible bridge structure more
closely, and testing a lower-detail collision mesh for reconstruction-oriented
simulation.

## Main Changes Made on 2026-04-17

### 1. Bridge orientation was iteratively corrected in the world files

The bridge was repeatedly rotated in the world frame based on Gazebo
observation until its visible pose matched the intended scan frame more
closely.

Updated files:

- `worlds/bridge_inspection_fast.world`
- `worlds/bridge_inspection.world`

The world-level yaw was used as the primary orientation control so the bridge
could be aligned against the global coordinate frame during scan debugging.

### 2. The bridge visual mesh and collision strategy were separated

The bridge model was reworked so:

- the visible bridge still comes from the original bridge mesh
- collision could be switched independently for testing

The original hand-built box and cylinder collision proxy was first used for
debugging, and later replaced with a decimated collision mesh:

- `/home/su/bridge_collision_30000.stl`

This allowed a reconstruction-oriented collision test while keeping the visible
bridge model unchanged.

Updated file:

- `models/bridge_model/model.sdf`

### 3. Collision debug visuals were added temporarily

To understand the difference between the simplified collision proxy and the real
bridge mesh, a set of semi-transparent debug visuals was added to the model.

These debug visuals made it easier to inspect:

- deck proxy
- rail proxy
- girder proxy
- abutment proxy
- pier proxy

This helped reveal that the collision approximation differed significantly from
the visible bridge geometry and could distort the meaning of lidar-based
reconstruction experiments.

### 4. A dedicated left-side bridge scan profile was introduced

The scan planner was no longer limited to a simple deck-edge pass. A dedicated
left-side profile route was created so the UAV could:

- approach the left bridge edge
- move outside the left side of the bridge
- descend below the deck edge
- scan along the left bridge side
- climb back toward the bridge edge
- later return to the bridge deck through the landing logic

Updated files:

- `scripts/generate_scan_pattern.py`
- `missions/scan_patterns/bridge_scan_config.yaml`

### 5. The side-scan direction and yaw logic were corrected

The side-scan route was adjusted so:

- the scan path moves along the positive `x` direction during the first pass
- the UAV yaw faces `-y` on the left side

This was done because the previous behavior caused:

- scan progression in the wrong `x` direction
- UAV heading away from the bridge instead of toward it

### 6. The side-scan height was lowered significantly

Based on experimental feedback, the left-side scan was moved much lower so the
UAV would observe the bridge side rather than only the upper deck region.

Updated values included:

- `side_scan_z_lower: -6.0`
- `side_scan_z_upper: -4.5`

This change was intended to improve side-view observability and reduce the
mapping drift caused by scanning above the bridge with too few useful features.

## Key Findings from the 2026-04-17 Tests

### 1. Waypoint generation updates were working

Previewed waypoints showed:

- correct `yaw` near `-1.571`
- scan progression toward positive `x`
- bridge-side route stages such as:
  - `left_edge_approach`
  - `left_outer_approach`
  - `left_descend`
  - `left_side_lower`

This confirmed that the route generator had moved beyond the old bridge-top
sampling pattern.

### 2. The UAV no longer flew unnecessarily high

After lowering the local scan heights, the UAV stayed closer to the bridge side
instead of rising too far above the structure.

### 3. FAST-LIO2 remained usable but still drifted during some phases

Mapping behavior improved in some segments, and certain intervals became more
stable than before. However, drift and misalignment still appeared:

- when the UAV moved into poorly constrained viewing regions
- near the beginning and end of some side-scan segments
- after returning toward the deck

This reinforced the conclusion that path quality and viewpoint selection are
still tightly coupled to map stability.

### 4. The bridge model still needed better alignment with the world frame

Even after several rotations, the bridge was still not perfectly aligned to the
global axes. This directly affected:

- side-scan path interpretation
- collision overlap
- heading correctness
- debugging difficulty

This was one reason the bridge pose kept being refined during the session.

## Current State After the 2026-04-17 Work

At this stage, the project now has:

- a dedicated bridge-side scan path instead of only a deck-level scan
- corrected left-side yaw logic
- a lower side-scan path that can dip below the deck edge
- world-level bridge orientation refinement
- a testable 30000-face collision mesh for more realistic lidar interaction

The remaining practical issues are:

- final bridge orientation still requires some manual alignment against the
  world frame
- collision geometry and visible geometry still need careful validation
- FAST-LIO2 drift is improved but not fully solved

## Recommended Next Steps After the 2026-04-17 Work

1. Finalize the bridge pose in the world so the visible bridge and scan frame
   are consistent.
2. Compare `fast` and `reconstruction` collision strategies in terms of:
   - RTF
   - scan realism
   - mapping stability
3. Continue refining the left-side scan route until:
   - the UAV no longer clips rails or bridge edges
   - the side scan stays within feature-rich bridge geometry
4. Re-test Fast-LIO2 after the bridge pose is finalized, because orientation
   errors can contaminate both path planning and scan interpretation.
