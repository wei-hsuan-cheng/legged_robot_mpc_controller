# Pineapple Terrain Perception

## Pipeline

The arm-free Pineapple carries a simulated Livox Mid-360 above its chassis.
The local perception module provides timestamped scan deskew, CPU elevation mapping and planar segmentation.
MuJoCo provides the recorded Mid-360 scan pattern and lidar overlay.
The mapping pose is different: Pineapple uses its wheel-aware linear KF, not simulator ground truth.

```text
IMU + joint states + scheduled wheel contacts -> linear KF -> odom -> base_link
Mid-360 returns + timestamped estimated TF -> elevation map -> planar regions
segmented map -> gait supervisor (wheel drive or trot) + swing landing height, clearance and foothold -> full-body inverse-dynamics MPC
```

The KF owns `odom -> base_link`; robot_state_publisher supplies the fixed `base_link -> mid360_link` transform.
The mapper deskews each scan with this estimated TF and publishes in `odom`, the MPC's frame.
Ground-truth odometry is used only for test measurements.
The MPC does not import the scene XML or a ground-truth terrain profile.
This is local terrain feedback, not lidar-inertial localization or global route planning.
Perception chooses the gait and shapes the swings; everything else (contact model, costs, commanded velocity, balance) stays the proprioceptive locomotion.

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

## Gait Selection

With `terrain_perception:=true` and no gait requested by the operator, `ocs2.gait.autoSwitch` chooses between rolling (the velocity ladder: wheel drive) and stepping (trot) in `TerrainGaitSupervisor`.

- Flat, gentle or planar terrain: rolling. Along each tire's track the supervisor scans the map from `lookBehind` behind the tire to `lookAhead` plus the command speed times `lookAheadTime` ahead, and measures the height jump between cells `edgeBaseline` apart. On one fitted plane only the part of a jump its slope does not explain counts, so a ramp of any slope is no edge.
- A height discontinuity of `edgeHeight` (2.5 cm) on either track, an unknown stretch longer than `maxGap`, or a map that disagrees with proprioception (see Swing References), asks for stepping, early enough for the new gait to be spliced in before the tire gets there.
- Stepping lasts until no jump of `releaseEdgeHeight` (2 cm) is left and `minDwellTime` has passed since the last request, so map noise around the thresholds cannot switch gaits in the middle of a rough patch. A request outlives a missing or stale map by `mapHoldTime`.
- Balance stepping (`balance`, off by default): a base that slides sideways faster than `lateralVelocity` or rolls more than `roll` while rolling asks for stepping, until its low-passed lateral speed and roll stay below `releaseLateralVelocity` and `releaseRoll` for `releaseTime`. It needs no map, and starts stepping only from rolling, not in the first `minDwellTime` after a return to rolling. Pineapple keeps it off: after 0.2 s sideways pushes while driving at 0.25 m/s on flat ground, wheel drive alone recovered from 50 and 80 N, while switching to trot doubled the peak sideways speed at 50 N (0.35 to 0.74 m/s) and fell at 80 N. Both fell at 110 N.

An operator gait request (teleop or `--gait-sequence`) overrides the supervisor. The controller log prints each decision as `[TerrainGait] t=... trot (edge): jump ... m at ... m on the left track`.

## Swing References

During stepping, each future swing gets its landing height and swing height from the map, and a touchdown on a step corner is moved; contact planes, costs and the other footholds stay proprioceptive.

- The touchdown point is predicted from the desired base velocity. The landing height is where the tire's circle first meets the mapped surface there, so a tire landing near a step rests on its corner instead of a cell under its center.
- A tire that would rest on a corner (its circle meets the map more than `cornerTolerance` above the cell under its center, within `footholdMargin` along the path) slides off it or must climb a step the contact model does not know. Its touchdown moves to the nearest point ahead along the path, at most `footholdShift` (8 cm) away, where the tire sits flat, and behind only if there is none ahead: moved back from a riser, the tire is parked against it and its next stance rolls into it. The foot-position cost tracks the moved touchdown with `footholdWeight`. Unknown cells are no reason to move a touchdown, nor a place to move it to.
- The swing apex clears the highest sensed point between lift-off and half a wheel radius past touchdown by `clearance`; the gait template's swing height is replaced by what that needs, within `minSwingHeight` and `maxSwingHeight`.
- The map's heights are relative: each standing tire's mapped ground is tied to its proprioceptive ground height, which absorbs odometry height drift.
- A landing more than `maxStepHeight` from the lift-off height, a swing the map does not cover or a stale map keeps the proprioceptive reference. Each swing's references are latched at lift-off.
- Map against proprioception: with aligned odometry the offset between a stance tire's proprioceptive ground and the map under it is map noise (95th percentile about 1 cm in the gauntlet runs). A tire spinning against a riser makes the wheel odometry slide, and the map slides with it under the tires (the lidar does not see the ground right below the robot). An offset beyond `consistency` (2.5 cm) for `consistencyTime` means the map's steps are not where it shows them: for `consistencyHold` (1.5 s) new swings keep the proprioceptive references, a swing in flight keeps its latched ones, and the gait supervisor asks for steps (`misaligned`).

The settings are `ocs2.reference.terrainPerception` (map age, step limit, clearance, swing height range, foothold shift) and `ocs2.gait.autoSwitch`. The foothold shift needs `taskSpaceFootCost` active; Pineapple activates it with all its own weights zero, so only moved touchdowns are tracked.

## Mapping Assumptions

The mapper starts with a small flat patch beneath the seated robot, then uses lidar measurements.
Per scan and cell it keeps the top surface: the variance-weighted mean of the returns within the Mahalanobis gate of the highest one. Near, steep returns are noisier than far, shallow ones, so the highest return alone biased near cells upward.
The KF does not observe its odom height, which drifts on ramps; each scan's median offset to the confident map cells moves the whole map, as in elevation_mapping_cupy (`drift` in `terrain_perception.yaml`).
Plane segmentation fits planes within 0.8 cm (`ransac.epsilon`, `global_plane_fit_distance_error_threshold`), so ground and a 2 cm tile are separate planes.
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
Gauntlet trials (`tests/pineapple_perception_demo.py`, 0.25 m/s, KF feedback, 200 Hz MPC, gait chosen by the supervisor) are analyzed with `tests/tuning/gait_switch_report.py` (edges, swings, clearance, base-down incidents per section) and `tests/tuning/map_datum_offline.py` (map against proprioception, odometry slip).

- Gentle section (0.8-7.2 m: flat, ramps, gentle tiles): wheel drive in every run, 0.242 m/s mean, roll under 0.2 degrees.
- Hard section (7.8-17.0 m): trot for 38-53% of the time, every step that needs it reached in trot, 0.21-0.24 m/s mean. Since the corner-avoiding footholds, 1 fall in 9 runs (at the 40 mm step).
- Brutal section (17.6-27.1 m: a 57/32 mm riser, tile rows, a 12 degree ramp to a 21-25 cm platform, a 6 cm drop, a 12 degree descent): 2 of the 8 perceptive runs that reached it crossed it. The blind trot (`--blind --gait trot`, no lidar or mapping) crossed it 2 of 2, but the same blind trot with the perception processes running fell (0 of 1).
- The perception processes (simulated lidar ray casting in the MuJoCo process, mapper, segmentation) share the VM's 8 cores with the MPC: the 95th percentile MPC update gap rises from 6 to 11-14 ms in every run with them, whether or not the MPC uses the map. In this simulation that load, not the perception logic, is the largest difference from the blind baseline; on a robot, perception runs on its own computer without ray casting.
- At the 57 mm riser both the blind and the perceptive trot stall for 1-2 s with the stance tires against its face. The tires spin, the wheel odometry advances at the commanded speed while the base stands still (16-50 cm per stall; the estimator's 0.5 m/s slip gate does not fire at 0.25 m/s), and the map slides with it. The map-against-proprioception check fires within about 0.2 s of such a slide.
- Moved touchdowns land within about 4-5 cm of their target (75th percentile); forward moves fall 1-4 cm short. A 10 times larger foothold weight did not change the outcome at the riser.
