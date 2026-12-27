# Pineapple Terrain Perception Checkpoint

## Scope and Baseline

Work starts on `feat/terrain_perception`, branched from `jazzy` at `7dcbc66` on 2026-12-26.
The working tree was clean before the branch was created.
The pipeline uses Livox-pattern MuJoCo scans, timestamped TF deskew, probabilistic CPU elevation mapping and sliding-window/RANSAC planar segmentation.
For Pineapple, the wheel-aware linear KF remains the only base-pose feedback source; simulator ground truth is reserved for evaluation.
The perception map must stay in that estimator's `odom` frame, without a second publisher of `odom -> base_link`.
The existing estimator's ROS odometry does not currently export pose covariance, so no covariance-aware scan fusion is claimed.
Use conservative map variance growth and short local memory; lidar-inertial localization remains a separate future milestone.

## Implementation Plan

1. Mount the Mid-360 in matching URDF/MJCF frames, with timestamped scans and viewer returns.
2. Build local perception nodes with Pineapple-specific frames, footprint, map dimensions and processing parameters.
3. Consume immutable terrain snapshots on the MPC solver thread; use sensed relative heights and local normals without importing scene geometry.
4. Correct the wheel plane-offset convention before inclined normals are used.
5. Validate models, stale/unknown maps and old behavior when disabled, then run flat and staged terrain trials.
6. Record logs, metrics, plots and demo videos; report failures and limitations explicitly.

## Initial Findings

Pineapple's xacro accepts `use_lidar` but currently creates no lidar hardware sensor.
Its eight MPC joints and wheel KF already support stepping and per-wheel ground-height changes.
The old height-only swing reference cannot anticipate an upcoming obstacle.
The rolling equality currently subtracts a vertical height from a normal projection; inclined planes require the signed plane offset instead.
Long occlusion filling can invent traversable surfaces inside shadows; Pineapple must use short fill limits and keep unknown terrain distinct.
The VM's container filesystem has about 1 GB free at the start; recordings must go to the Mac-mounted repository, not the container overlay.
No simulation or build result has been obtained for this new branch yet.

## Implementation Checkpoint

The arm-free model now includes a top-mounted, inverted Mid-360 at `[0.14, 0, 0.25]` in `base_link`, tilted 10 degrees.
The reused official CAD meshes and fixed transform are included in both descriptions.
MuJoCo 3.13 loads the assembled model; URDF and MJCF both total **11.185 kg**, including the 0.265 kg sensor.
The sensor inertia is an engineering approximation, not an identified inertia.
The old stand-up trajectory is retained and still needs validation with this added mass.
The manipulator's physical model is unchanged.
The new `terrain_perception:=true` launch selects the package's two perception nodes, estimated `odom`, Pineapple-sized self filtering and short shadow fill.
It rejects ground-truth feedback, missing estimators, missing lidar and other robot variants.
The MuJoCo viewer uses its existing `viewer_overlay.lidar_color` and L/Shift+L controls, not a new renderer.
MPC receives immutable segmented maps, fits region normals off the solver thread and updates rolling plane offsets and swing height references.
Unknown/stale near-term coverage stops horizontal reference intent; existing proprioceptive contact handling remains the fallback.
This is a local terrain-reference adapter, not global planning, SLAM or automatic route/gait selection.
The first build failed because Grid Map enables Eigen plugins globally but the MPC core lacked its include directory.
Adding the explicit `grid_map_core` core dependency fixes that include failure; the Release rebuild is in progress.
New unit checks cover map cell coordinates, inclined-plane offsets, unknown/stale input and invalid sampling requests.
Python launch/test files pass syntax compilation.
No closed-loop locomotion result is claimed at this checkpoint.

## Build and Static Acceptance

The Release build and install succeeded in `ros_jazzy` (about 12 minutes for the full rebuild).
An incremental rebuild/install includes the excessive-step reference guard.
All seven selected C++ regressions pass, including the new terrain sampler, wheel contact kinematics, swing/flight, gait heights/transitions, torque window and jump reference.
All 13 launch tests pass, including opt-in lidar, estimated-feedback enforcement, source YAML preservation and perception RViz selection.
All 10 Pineapple model/composition checks pass with Python MuJoCo 3.13.
The pre-lidar stand-up hash is deliberately not changed; its test now documents the 0.265 kg physical-model difference instead of falsely asserting that the trajectory was regenerated.
Early CTest invocations during relinking/install produced a stale-library lookup and a transient executable permission failure; the post-install run passes all seven checks.
The first flat trial is running in isolated ROS domain 226, requested MPC 200 Hz, with KF feedback and perception enabled.
MuJoCo reports the expected 800,000-point Mid-360 pattern, 20,000 returns/frame at 10 Hz and best-effort `/livox/lidar`.
New CppAD libraries are generated under `/root/ocs2_ros2_ws/auto_generated/pineapple/chassis_only_mid360`, not the source tree.

## First Closed-loop Results

`demo_videos/terrain_perception/flat_initial`: SUCCESS, KF feedback, 200 Hz requested, live map enabled.
Stand-up succeeds on the retained pre-lidar plan.
The 0.2 m/s command tracks 0.182 m/s; displacement is 1.800 m, lateral drift 4.3 mm and yaw change 0.0064 rad.
Maximum post-takeover pitch is 0.0344 rad, including the remaining height-rise transition.
Logged actual MPC rate is approximately 191-192 Hz.
The original map-age diagnostic incorrectly mixed wall time and scan simulation time; `TerrainProbe` now uses received GT timestamps strictly as a diagnostic receipt clock, never as mapping/control feedback.
Do not use the flat_initial map_age values.

`gauntlet_initial_live` was intentionally interrupted before stand-up because software OpenGL slowed the full scene to about 0.02 simulated seconds per wall second.
Its screenshot verifies that the physical sensor and return overlay render correctly.
Rendering remains unchanged in the simulator; timing acceptance runs are headless, with recorded states and scans replayed separately.

`gauntlet_headless`: SUCCESS over 45 s after takeover, trot at 0.25 m/s, reaches x=8.33 m.
Maximum roll/pitch are 0.0906/0.0415 rad.
It drifts y=1.65 m without steering, so this trial does not validate the narrow one-wheel obstacles near the centerline.
`gauntlet_full` adds the existing harness's estimated-state heading/line correction, 0.3 m/s trot, and records nearby timestamped scans for replay.
At this checkpoint it has passed x=20 m without a fall.
RTI equality residuals can be large during stepping despite zero solver exceptions; successful balance is not a certificate of horizon-wide dynamic feasibility or hardware safety.

## Full-course Limit and Viewer Request

`gauntlet_full` fell at 87.36 s after takeover, near x=20.9 m on the 12-degree brutal slope, after crossing the gentle/hard fields, ramps and split-height supports.
The filtered map was fresh: receipt age median/p95/max 0.132/0.152/0.182 s, so this is not a stale-map stop.
The failure replay is `demo_videos/terrain_perception/gauntlet_failure.mp4`; no successful full-course claim is justified.
Review found that current swing endpoints are recomputed during flight and that a shared support datum can couple unequal wheel heights; swing latching and per-foot datum corrections are now in the working tree and built, but have not been validated in closed loop.
The user requested cheaper native lidar rendering: the heading-aligned square now has side 0.9776 m (twice the nominal 0.4888 m tire-to-tire width), with 5 cm 3D voxels.
Only `viewer_crop_boxes` and `viewer_voxel` change; scan rate, point count, map resolution and perception input are unchanged.
The native viewer screenshot `demo_videos/terrain_perception/viewer_crop.png` confirms the sparse square overlay.
`viewer_crop_test` stayed upright and tracked 0.137 m/s from a 0.15 m/s command, but hit the wall-clock timeout at 7.88 of 8 requested simulated seconds; it is not an acceptance-test pass.
Software OpenGL in the VM remains slower than real time, even with the smaller overlay; the crop does not establish real-time native rendering.
The capture is `demo_videos/terrain_perception/viewer_crop_live.mp4`.

## Manual-Test Build Checkpoint

The Release build in `ros_jazzy` completed successfully: 22 packages, including the controller and its dependency closure.
The mapper and segmentation executables are installed under `/root/ocs2_ros2_ws/install/legged_robot_mpc_controller/lib/legged_robot_mpc_controller`.
`robot.launch.py --show-args` succeeds and exposes the terrain-perception arguments.
No simulation was started for this build-only request; the latest swing/datum changes still need a closed-loop retest.
Build output: `demo_videos/terrain_perception/build_for_manual_test.log`.

## Display Crop Follow-up

Both point-cloud displays now use side L=3W=1.4664 m and 5 cm voxels, superseding the earlier 2W request.
MuJoCo uses its existing heading-aligned display crop.
RViz subscribes to `/terrain/lidar/display`, produced by a separate display-only node using estimated TF; the mapper still receives the unchanged `/livox/lidar` scan.
The filter is launched only with RViz and skips work without display subscribers.
It uses scan-stamp TF for visualization, not per-return deskew; the mapping deskew path is unchanged.
The updated package builds and installs successfully; seven crop/message/configuration tests and thirteen launch tests pass.
An isolated ROS-domain round-trip using static TF verifies that the installed executable publishes the cropped, voxel-reduced cloud over best-effort QoS.
No user's simulator was stopped or relaunched; restart the launch to apply both display updates.

## Perceptive Locomotion Research Direction (Not Implemented)

The current gait is still commanded/speed-selected; plane segmentation does not choose wheel-drive versus stepping or contact timing.
Grandia et al., *Perceptive Locomotion through Nonlinear Model Predictive Control* (TRO 2023), is the closest model-based extension: commanded gait, local convex foothold regions, joint torso/foot optimization and SDF collision costs.
See sections III, IV-E/F and VI-A: https://arxiv.org/abs/2208.08373 .
The important missing features here are region-boundary constraints, wheel/leg terrain collision clearance and contact-event reconciliation, not a replacement of WB-ID dynamics.
For rolling phases, constraints must cover the wheel's moving contact path and swept geometry rather than copying a stationary quadruped foothold constraint.
Fankhauser et al., *Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization* (2018), motivates propagating pose uncertainty into the local map without requiring lidar correction of odometry: https://doi.org/10.1109/LRA.2018.2849506 .
Miki et al., *Learning robust perceptive locomotion for quadrupedal robots in the wild* (2022), motivates adapting reliance on exteroception when it conflicts with proprioception: https://leggedrobotics.github.io/rl-perceptiveloco/ .
A deterministic confidence-weighted reference scheme would be our own adaptation of that principle, not a reproduction of their trained recurrent policy or its robustness.
*ANYmal-Parkour / Learning Agile Navigation for Quadrupedal Robots* (2024) offers skill-selection and occlusion-aware reconstruction ideas, but transferring its learned skills to Pineapple would require new training: https://sites.google.com/leggedrobotics.com/agile-navigation .
*Rolling in the Deep* provides a wheel/step hybrid trajectory-optimization reference, not evidence that its quadruped design transfers directly to a balancing wheeled biped: https://arxiv.org/abs/1909.07193 .
Recommended order: map confidence and consistency, safe wheel-support regions/corridors, terrain collision clearance, contact-event handling, then terrain-aware gait supervision with hysteresis.
Preserve balance priority and benchmark every addition against the existing proprioceptive-only and current perceptive baselines.

## Self-contained Perception Build

The mapper, map processing, plane segmentation and ROS conversion helpers now live in this package's `src/perception` and matching include directory.
The separate `legged_robot_terrain_perception` library and two ROS executables keep perception outside the MPC solve thread.
All runtime package selections, manifest dependencies, VCS entries and documentation use the local implementation.
The port preserves the existing scan fusion, deskew, segmentation algorithms and Pineapple configuration; it does not implement the research recommendations above.
The Release dependency build completed successfully: 20 packages in 2 min 24 s, followed by a successful incremental build/install.
Four selected C++ regression executables pass: elevation mapping, plane segmentation/map processing, perceived-terrain sampling and wheel-contact kinematics.
All 23 Python launch/display checks pass.
Both mapping executables resolve under the installed `legged_robot_mpc_controller` package and link to its local perception library.
No locomotion test was started for this refactor; the user will evaluate it before further control changes.
Build logs: `demo_videos/terrain_perception/local_perception_build.log` and `local_perception_incremental.log`.

## Activation Substitution

Pineapple YAML now uses `terrainPerception.activate: $(var terrain_perception)`, matching the existing launch-variable style.
The launch no longer mutates that YAML field or rewrites the temporary YAML just to enable perception.
The argument directly controls both the perception nodes and MPC adapter, including false; prerequisite checks remain.
Only an explicit base-height override still needs the pre-existing temporary-YAML rewrite.

## Push Checkpoint

The user requested pushing the current implementation on `feat/terrain_perception` before further research-driven modifications.
This checkpoint includes local perception, estimated-state terrain references, the 3W/5 cm display crop, direct YAML activation substitution and regression tests.
Full-course robustness remains unresolved; the latest swing-latching and per-wheel datum changes are built but still await closed-loop retesting.
Raw recordings, replay archives and build logs remain untracked/ignored and are not part of the commit.
