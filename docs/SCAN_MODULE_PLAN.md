# Bridge Scan Module Plan

This document turns the first two research steps into concrete engineering work inside `bridge_uav_project`.

## Goal

Build a bridge-oriented scan planning pipeline that starts with a strong deterministic baseline and then measures reconstruction quality so later work can add adaptive replanning.

## Step 1

### Name

Rule-based bridge scan waypoint generation

### Research purpose

Create a stable baseline that removes manual keyboard flying from the main experiment loop.

### Inputs

- Bridge bounding box or approximate dimensions
- Bridge center pose in the Gazebo world
- Preferred scan axis
- Safe stand-off distance from the bridge
- Layer heights
- Lane spacing
- Flight speed
- Yaw policy

### Outputs

- A waypoint CSV under `missions/waypoints/`
- Metadata JSON describing how the route was generated
- A reproducible parameter file under `missions/scan_patterns/`

### Baseline path design

The initial version should generate a serpentine scan with these passes:

- left-side longitudinal scan
- right-side longitudinal scan
- optional top scan
- optional under-bridge scan placeholder for later extension

Each side is divided into height layers. Each layer contains evenly spaced waypoints along the bridge length. Adjacent layers reverse direction to reduce unnecessary turning.

### Coordinate convention

Assume bridge length is aligned with the world `x` axis in the first baseline.

- `x`: bridge longitudinal direction
- `y`: left-right offset from bridge center
- `z`: scan height

If the bridge is rotated later, add a rigid transform after generation rather than rewriting the planner.

### Algorithm

1. Read scan config.
2. Compute bridge bounds:
   `x_min`, `x_max`, `y_center`, `z_min`, `z_max`.
3. Generate scan layers between `z_min + lower_margin` and `z_max + upper_margin`.
4. For each layer, sample waypoints from `x_min - entry_margin` to `x_max + exit_margin`.
5. Place left-side and right-side tracks at fixed `y` offsets.
6. Assign yaw so the lidar faces the bridge surface.
7. Export route and route metadata.

### What counts as done

- The same config always generates the same path.
- The generated path is easy to visualize and inspect.
- The path can be converted later to MAVROS mission items or offboard setpoints.

### First experiments

- Compare one-side vs two-side scan.
- Compare one layer vs three layers.
- Compare coarse lane spacing vs dense lane spacing.

## Step 2

### Name

Reconstruction coverage evaluation

### Research purpose

Measure whether the generated path actually reconstructs the bridge well enough. This becomes the bridge between offline planning and later adaptive replanning.

### Inputs

- Point cloud exported from Fast-LIO2 mapping
- Bridge bounding box or region of interest
- Coverage voxel size
- Minimum point count threshold per voxel

### Outputs

- Coverage report JSON under `logs/`
- Covered voxel ratio
- Sparse or uncovered region list
- Optional CSV of low-coverage target cells for later rescan planning

### Baseline metric design

Start simple and robust with occupancy-style metrics:

- total voxels in bridge ROI
- observed voxels
- coverage ratio
- per-height-layer coverage
- per-side coverage if the ROI is split

Later you can add:

- point density
- normal consistency
- cloud-to-mesh distance
- surface completeness

### Baseline algorithm

1. Read a point cloud file exported as CSV or XYZ text.
2. Keep only points inside the bridge ROI.
3. Discretize the ROI into voxels.
4. Count points per voxel.
5. Mark a voxel as covered if point count exceeds threshold.
6. Compute global and per-layer coverage statistics.
7. Save a machine-readable report for plotting and later replanning.

### What counts as done

- A single command evaluates a reconstructed scan.
- The output clearly identifies weakly covered areas.
- The result can be compared across different scan trajectories.

### First experiments

- Compare coverage under different lane spacing.
- Compare coverage under different stand-off distances.
- Compare top-only vs side-plus-top scans.

## Suggested file mapping

- `scripts/generate_scan_pattern.py`
  step 1 implementation
- `scripts/export_px4_mission.py`
  convert baseline waypoints into a mission artifact for QGC/PX4 workflow
- `scripts/upload_csv_mission.py`
  upload baseline waypoints directly to PX4 through MAVROS mission services
- `scripts/evaluate_coverage.py`
  step 2 implementation
- `missions/scan_patterns/bridge_scan_config.yaml`
  baseline scan parameters
- `missions/waypoints/*.csv`
  generated waypoint routes
- `logs/*coverage*.json`
  evaluation reports

## Near-term roadmap

### Phase A

Use rule-based waypoints plus mission export to produce a repeatable baseline experiment.

### Phase A.1

Validate the mission pipeline with a dry-run uploader before testing against a
live MAVROS connection.

### Phase A.2

Use a local offboard follower for the actual bridge scan execution path in
simulation. This keeps the planner output in the same local coordinate frame as
Gazebo, Fast-LIO2, and the bridge ROI evaluator.

### Phase B

Feed Fast-LIO2 output into the coverage evaluator and compare multiple scan configs.

### Phase C

Use uncovered regions from step 2 to trigger supplementary scan segments. That becomes the adaptive planning contribution.
