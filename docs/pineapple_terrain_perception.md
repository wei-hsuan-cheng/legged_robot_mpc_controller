# Pineapple Terrain Perception

## Pipeline

The arm-free Pineapple carries a simulated Livox Mid-360 above its chassis.
The local perception module provides timestamped scan deskew, CPU elevation mapping and planar segmentation.
MuJoCo provides the recorded Mid-360 scan pattern and lidar overlay.
The mapping pose is different: Pineapple uses its wheel-aware linear KF, not simulator ground truth.

```text
IMU + joint states + scheduled wheel contacts -> linear KF -> odom -> base_link
Mid-360 returns + timestamped estimated TF -> elevation map -> planar regions
segmented map -> rolling contact planes + swing clearance -> full-body inverse-dynamics MPC
```

The KF owns `odom -> base_link`; robot_state_publisher supplies the fixed `base_link -> mid360_link` transform.
The mapper deskews each scan with this estimated TF and publishes in `odom`, the MPC's frame.
Ground-truth odometry is used only for test measurements.
The MPC does not import the scene XML or a ground-truth terrain profile.
This is local terrain feedback, not lidar-inertial localization, global route planning or automatic gait selection.

The mapper, map processing, segmentation and message helpers live under `src/perception` and `include/legged_robot_mpc_controller/perception`.
They build as a small independent library and two ROS executables within this package; no separate perception repository is required.
Algorithm provenance and paper references are recorded in `src/perception/SOURCE.md`.

## Run

Import the package dependencies and build `legged_robot_mpc_controller`; its mapper and segmentation nodes are included.
Then source the workspace and run:

```bash
ros2 launch legged_robot_mpc_controller robot.launch.py \
  robot_name:=pineapple mpc_freq:=200 \
  terrain_perception:=true mujoco_model_file:=scene_gauntlet.xml \
  base_command_device:=gui rviz:=true mujoco_headless:=false
```

Click Stand Up before driving.
For a DualSense, use `base_command_device:=joystick` instead.
The MuJoCo viewer draws the latest lidar frame with crop, voxel and height-color settings.
The heading-aligned display square has side $L=3W=1.4664$ m, using the nominal tire-to-tire width $W=0.4888$ m.
It shows one return per 5 cm voxel; this affects visualization only, not the lidar scans or map resolution.
RViz uses the same square and voxel size on `/terrain/lidar/display`; mapping still uses `/livox/lidar`.
The display-only filter runs when RViz is enabled and skips scans when it has no subscribers.
L toggles returns and Shift+L changes the color mode; `lidar_color:=height|elevation|time|line` chooses the initial mode.
RViz opens the estimated robot, sensed elevation map, planar boundaries and lidar returns.
`terrain_perception:=false` restores the proprioceptive-only reference path and does not start the mapper or segmentation.
The YAML sets `terrainPerception.activate: $(var terrain_perception)` through the normal launch parameter substitution, so the same argument controls the nodes and MPC adapter.
The physical sensor remains part of the model even when its scans are disabled.

## Contact References

For a sensed surface point $p_s^W$ and upward unit normal $n^W$, the rolling constraint uses the plane offset

$$
d = (n^W)^\top p_s^W,
\qquad
e_n = (n^W)^\top p_c^W - d.
$$

Here $p_c^W$ is the instantaneous tread contact point, not the wheel center.
Using vertical height directly in place of $d$ is valid only for a horizontal plane.
Normals are fitted to segmented regions outside the solver thread; the solver reads an immutable map snapshot.
The current proprioceptive support height anchors the map's relative heights without resetting the KF.
Future terrain is sampled along a constant-command preview of each wheel's motion.
The adapter updates swing landing height and raises clearance above the highest known point along that preview.
It does not fix the optimized horizontal foothold or replace the full-body dynamics.
Yaw-dependent wheel motion and an optimized foothold search are not implemented in this preview.

Map age, allowable height change, clearance, normal tilt and preview duration are configured under `ocs2.reference.terrainPerception`.
Unknown or stale near-term coverage suppresses horizontal command intent; balancing and proprioceptive contact handling remain active.
Unknown terrain is not converted into flat ground.
This guard is a reference limiter, not a certified stopping-distance constraint or collision guarantee.

## Mapping Assumptions

The mapper starts with a small flat patch beneath the seated robot, then uses lidar measurements.
Pineapple uses short fill limits because long occlusion filling can hide steps or drops.
The `known` layer includes both measured and locally filled cells.
The elevation map represents one height per horizontal cell; it does not represent overhangs or arbitrary 3D obstacles.
The reused shadow processing primarily works along map x, so strong turns and sideways traversal need separate validation.
The KF odometry message currently omits pose covariance; map variance growth is conservative aging, not covariance-aware pose fusion.
There is no loop closure or automatic map reset after an estimator-frame reset.

The URDF and MJCF both include the 0.265 kg sensor, totaling 11.185 kg.
The sensor inertia is approximate.
The existing stand-up trajectory was generated for the 10.92 kg robot and is retained for validation under this small mass difference.
Its generation metadata has not been rewritten to claim a new optimization.

## Validation

Implementation and test progress is recorded in [the checkpoint](design_notes/terrain_perception_handoff.md).
Closed-loop terrain acceptance is pending; model loading and matching masses have been checked.
