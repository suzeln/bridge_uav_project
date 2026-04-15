# Fast-LIO2 Drift Analysis

**Date:** 2026-04-15

## Symptoms

- The reconstructed bridge map drifted even while the UAV was stationary.
- The map became much worse when the UAV rose above the bridge deck.
- After descending back toward the bridge, large map misalignment appeared.

## Likely Causes

### 1. The bridge collision model was too simple

Gazebo lidar ray simulation depends primarily on collision geometry, not only on
the visual mesh. After the bridge model was simplified for performance, the
side rails disappeared from collision. This removed stable vertical features
that are important for scan registration.

### 2. The FAST-LIO simulation config had an IMU topic mismatch

The previous `mid360_sim.yaml` pointed to:

- `/iris_3d_lidar_360_0/livox/imu`

But the Gazebo IMU model publishes:

- `/livox/imu`

This kind of topic mismatch can create severe odometry drift or completely
invalid LiDAR-IMU fusion behavior.

### 3. The old launch path did not actually use the simulation-specific config

The previous `mapping_mid360.launch` inside `fast_lio` hard-coded
`mid360.yaml`, so the intended simulation config was not reliably applied.

### 4. The pointcloud conversion bridge likely damaged the Livox message timing

The `pointcloud2livox.py` script repacked Livox custom messages and overwrote:

- `timebase`
- `offset_time`
- `line`

FAST-LIO is sensitive to Livox timing structure. Destroying that structure can
produce drift even when the UAV is not moving.

## Changes Made

- Added lightweight rail and girder collision proxies to the bridge model.
- Added a bridge-specific FAST-LIO config:
  `config/fast_lio/mid360_bridge.yaml`
- Added a local launch wrapper:
  `launch/fastlio_bridge.launch`
- Added a local startup script:
  `scripts/start_fastlio_bridge.sh`

## Recommended New Mapping Path

Use the raw simulated topics directly:

- lidar topic: `/livox/lidar2`
- imu topic: `/livox/imu`

Do not use `pointcloud2livox.py` for the bridge mapping baseline unless its
timing behavior is explicitly revalidated.

## Validation Checklist

1. Confirm topics exist:
   - `rostopic echo /livox/lidar2 -n 1`
   - `rostopic echo /livox/imu -n 1`
2. Launch bridge-specific FAST-LIO:
   - `bash scripts/start_fastlio_bridge.sh`
3. Keep the UAV stationary on the bridge deck.
4. Check whether the local map remains stable for 20 to 30 seconds.
5. Repeat with a short 5-waypoint flight.

## Next Recommended Experiment

Compare these two pipelines:

- raw `/livox/lidar2` + `/livox/imu`
- converted `/livox/lidar` + previous bridge converter

If the raw-topic pipeline is clearly more stable, retire the converter for this
simulation workflow.
