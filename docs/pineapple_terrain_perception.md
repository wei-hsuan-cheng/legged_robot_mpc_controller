# Pineapple Terrain Perception

## Pipeline

The arm-free Pineapple carries a simulated Livox Mid-360 above its chassis.
The local perception module provides timestamped scan deskew, CPU elevation mapping and planar segmentation.
MuJoCo provides the recorded Mid-360 scan pattern and lidar overlay.
The mapping pose is different: Pineapple uses its wheel-aware linear KF, not simulator ground truth.

```text
IMU + joint states + scheduled wheel contacts (+ Mid-360 position fixes) -> linear KF -> odom -> base_link
Mid-360 returns + timestamped estimated TF -> elevation map -> planar regions
segmented map -> terrain-timed steps while rolling (trot where the map is unknown or slid) -> full-body inverse-dynamics MPC
```

The KF owns `odom -> base_link`; robot_state_publisher supplies the fixed `base_link -> mid360_link` transform.
The mapper deskews each scan with this estimated TF and publishes in `odom`, the MPC's frame.
Ground-truth odometry is used only for test measurements.
The MPC does not import the scene XML or a ground-truth terrain profile.
This is local terrain feedback, not global localization or route planning: the KF's LiDAR fixes keep its pose consistent with the terrain around the robot, without a global map or loop closure, and it forgets its absolute height (see Modes).
Perception times the steps and shapes the swings; everything else (contact model, costs, commanded velocity, balance) stays the proprioceptive locomotion.

The mapper, map processing, segmentation and message helpers live under `src/perception` and `include/legged_robot_mpc_controller/perception`.
They build as a small independent library and two ROS executables within this package; no separate perception repository is required.
Algorithm provenance and paper references are recorded in `src/perception/SOURCE.md`.

## Modes

The same MPC runs in three configurations:

| Mode | Launch arguments | Estimator | Gait |
| --- | --- | --- | --- |
| 1. Blind (default) | `terrain_perception:=false` | kino + IMU | the velocity ladder (wheel drive; a vy command switches to trot and back) or an operator request |
| 2. Blind with LiDAR odometry | `terrain_perception:=false lidar_odometry:=true` | kino + IMU + LiDAR | as in mode 1 |
| 3. Perceptive | `terrain_perception:=true` | kino + IMU + LiDAR | rolling, with terrain-timed steps over the map's edges; trot as the fallback |

`lidar_odometry` defaults to the value of `terrain_perception` and starts the simulated Mid-360 (`enable_lidar`); `terrain_perception:=true lidar_odometry:=false` maps with the kino + IMU pose. It needs `floating_base_estimator:=humanoid_linear_kf`.

With LiDAR, each scan is matched point-to-plane against a local map of earlier scans, as in [FAST-LIO2 (Xu et al., arXiv 2107.06829)](https://arxiv.org/abs/2107.06829), and only the directions the scan constrains enter the linear KF as position rows, by the degeneracy-aware projection of [Wei et al., arXiv 2610.26550, Sec. III-D](https://arxiv.org/abs/2610.26550). The KF's state, process model and wheel rows are unchanged, and the rows move the estimate only along their own directions. On open flat ground a scan constrains the height alone, so the wheel odometry keeps xy; risers, walls and stair sides add the horizontal directions they face. The details are in the [estimator's README](https://github.com/wei-hsuan-cheng/legged_robot_state_estimator#controller-configuration).

The absolute height is forgotten, as robot-centric elevation mapping keeps only the terrain around the robot exact ([Fankhauser et al., CLAWAR 2014](https://doi.org/10.3929/ethz-a-010173654); [Fankhauser, Bloesch and Hutter, RA-L 2018](https://doi.org/10.1109/LRA.2018.2849506)). The KF shifts its base height and both tires' ground together toward the starting plane (`wheel.terrain.forgetTime` 10 s, at most `forgetRate` 0.02 m/s), which changes no height between the base and a tire; the mapper's per-scan height alignment (Mapping Assumptions) follows the shift. After a long stair the robot's height above the start is forgotten while the step it stands on and the next ones stay right. Fankhauser et al. build the map on the kinematic-inertial pose alone and widen the cell variances by its uncertainty; here the LiDAR keeps that pose from sliding with a spinning tire instead (Validation).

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

With `ocs2.gait.stepPlanner.activate` (Pineapple: `$(var terrain_perception)`), an edge no longer selects trot: the tires keep rolling and each steps over the edge on its own (Terrain-Timed Steps). Unknown terrain, a map that slid with the odometry, balance and edges closer than `stepPlanner.minEdgeSpacing` (0: never) still select trot.

## Terrain-Timed Steps

`TerrainStepPlanner` replaces the gait template on edges: no swing time, swing height or step height is configured. Each tire rolls until an edge of the sensed terrain is in its way and steps over it once, and when it lifts off, how long it swings, how high it lifts and where it lands come from the map and the robot's state. The idea of rolling by default and generating each leg's steps online follows [Bjelonic et al., IROS 2021](https://arxiv.org/abs/2010.06322), which times wheeled-legged steps from the robot's state rather than a fixed gait; optimizing a step's timing together with its footholds follows the phase-based parameterization of [Winkler et al., RA-L 2018 (TOWR)](https://doi.org/10.1109/LRA.2018.2798285). Here the trigger and the constraints come from the map, and the search is a small enumeration (0.3-0.7 ms per plan on the VM, Release).

- Edges and profile: along each tire's track (the highest of its center line and `trackHalfWidth` to either side), edges are found as in the gait supervisor. The profile gives, every centimetre, the height the contact point must keep for the tire's circle to clear the map, and whether the tire rests flat there (its circle meets the map within `cornerTolerance` of the cell under its center).
- Lift-off: a tire rolling at the base's pace lifts off before its circle meets a riser of height $h$, $\sqrt{r^2-(r-h)^2}$ before it, or before it tips over a drop's corner, by `liftOffMargin`, as late as that allows. A tire already stalled against a riser lifts from where it stands.
- Candidates: swing time $T$ from `minSwingTime` to `maxSwingTime` in 0.05 s, landing $s_d$ past the edge in 2 cm, three phase windows for the move along the track (up first, balanced, forward first) and three windows for the base's height change (below). For each, the apex is the lowest that keeps the swing spline the MPC tracks (cubics to and from the mid-swing apex) `clearance` over the profile at every 2 % of the phase.
- Constraints: the landing rests flat `landingMargin` to either side and short of the next lift-off; both legs' hip-pitch-to-tire-center distance stays in [`minLegLength`, `maxLegLength`] at quarter-swing samples and at the ends of the base's move, with the base at its planned height; the tire's peak speed, vertical and along the track, stays under `maxFootSpeed`.
- Cost: $J=w_T\,T+w_a\,a+w_l\,(s_d-s_{\text{hip}})^2+w_v\,v_b^2$, with $a$ the apex over the higher end, $s_{\text{hip}}$ the hip's position at touchdown and $v_b=0.75\,|\Delta h|/\tau$ the base's peak vertical speed when it rises by half the step's height difference $\Delta h$ over a smoothstep window $\tau$ (`swingTimeCost`, `apexCost`, `landingCost`, `liftSpeedCost`).
- Base: each step moves the base height reference by $\Delta h/2$ in the window the optimization picks: from `preLiftTime` before lift-off to mid-swing (the base up before the tire swings onto a high step), over the swing, or from mid-swing to a double support after touchdown (the base still low while the other tire lifts off below).
- Landing hold: the MPC's contact model does not know a step's edge, and a tire that had landed 4 cm past a riser was rolled back off it to stand under the base for the other tire's swing. After a planned step lands, its tire therefore tracks a point rolling on from the landing at the commanded pace (weight `stepPlanner.weight`) until it lifts again or `stanceHoldTime` has passed, and Pineapple lands at least `landingMargin` 6 cm onto the tread. [Grandia et al., T-RO 2023](https://doi.org/10.1109/TRO.2023.3275384) keep a stance foot on its segmented plane with a constraint (Sec. IV-F, Eq. 19, summed over the legs in contact); this is the same intent as a reference, so the contact model stays proprioceptive.
- Order: the two tires step one after the other with at least `doubleSupportTime` between. When the second tire's latest lift-off leaves no room, the first steps earlier (step-to: both tires up one stair before the next). A step within `latchTime` of lift-off is final and stays in the mode schedule.

The swing time follows the step's height through the constraints rather than a rule: the apex rises with the step, the vertical speed limit asks for $T\ge 3(z_{\text{apex}}-z_{\text{low}})/v_{\max}$, the reach limits ask for the base to rise in a longer window, and the lift-speed cost trades that against swing time. An edge with no feasible step is logged as `[TerrainStep] ... blocked`.

The swing-time range is a balance bound. On one rolling tire the base is a point foot sideways (a tire makes no roll torque), an inverted pendulum with time constant $\sqrt{z/g}=0.19$ s at Pineapple's 0.36 m, so single support must stay short, as step timing is bounded by the divergent dynamics for bipeds with passive ankles ([Khadiv et al., T-RO 2020](https://doi.org/10.1109/TRO.2020.2982584)). With the default 0.25-0.6 s the planner chose a 0.5 s swing at a 6 cm step, and the MPC threw the base off the stance tire (3 times its weight on that tire, both tires off the ground, 1.2 m/s sideways). Pineapple keeps single support near the trot template's 0.25 s (`minSwingTime` 0.25, `maxSwingTime` 0.35) and lets a high step use a faster tire (`maxFootSpeed` 3 m/s) instead of a longer swing.

## Swing References

In the stepping gait (trot), each future swing gets its landing height and swing height from the map, and a touchdown on a step corner is moved; contact planes, costs and the other footholds stay proprioceptive.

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
Without LiDAR the KF does not observe its odom height, which drifts on ramps; with it the KF forgets its absolute height (Modes). Either way each scan's median offset to the confident map cells moves the whole map, as in elevation_mapping_cupy (`drift` in `terrain_perception.yaml`).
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

## References

Each paper is cited where it is used above; this list says what is taken from it and what differs.

| Paper | Used in | Followed | Changed |
| --- | --- | --- | --- |
| [Xu et al., FAST-LIO2, arXiv 2107.06829](https://arxiv.org/abs/2107.06829) | Modes (LiDAR) | point-to-plane matching against a local map of earlier scans, PCA planes from the nearest map points, iterated update with re-association | only the position is matched, with the KF's position as the prior, and the result enters the linear KF as position rows instead of an iterated error-state KF on the IMU state |
| [Bai et al., Faster-LIO, RA-L 2022](https://doi.org/10.1109/LRA.2022.3152830) | Modes (LiDAR, via the estimator README) | hashed voxel map, each query searching a cell and its neighbors | one point per cell, cells dropped beyond a radius |
| [Wei et al., arXiv 2610.26550, Sec. III-D, Eqs. (17)-(19)](https://arxiv.org/abs/2610.26550) | Modes (LiDAR) | eigen-split of the matched points' information, only directions above a fraction $\gamma$ of the largest enter the update | $\gamma=0.01$ is ours (the paper gives none); the KF gain is projected onto the kept directions so the rows cannot move the unobserved ones |
| [Fankhauser et al., CLAWAR 2014](https://doi.org/10.3929/ethz-a-010173654); [Fankhauser, Bloesch and Hutter, RA-L 2018](https://doi.org/10.1109/LRA.2018.2849506) | Modes (height forgetting), Mapping Assumptions | robot-centric map: only the terrain near the robot must be exact, the absolute pose need not be | they map on the kinematic-inertial pose and widen cell variances by its uncertainty; here the KF forgets the absolute height and LiDAR corrects the pose, and map aging is not covariance-aware |
| [Bjelonic et al., IROS 2021](https://arxiv.org/abs/2010.06322) | Terrain-Timed Steps | wheeled-legged robot rolls by default and generates each leg's steps online from its state | the trigger and the step's timing, height and landing come from the map's edges, not from the leg's kinematic limits on flat ground |
| [Winkler et al., TOWR, RA-L 2018](https://doi.org/10.1109/LRA.2018.2798285) | Terrain-Timed Steps | step timing optimized together with footholds | a small enumeration over swing time, landing and phase windows on a 1D track profile instead of a nonlinear program |
| [Grandia et al., T-RO 2023](https://doi.org/10.1109/TRO.2023.3275384) | Terrain-Timed Steps (landing hold), Swing References | segmented planes as foothold regions; a stance foot kept on its plane (Sec. IV-F, Eq. 19, over the legs in contact); drift in the map tolerated by relaxing constraints | the landing hold is a tracking reference, not a constraint, so the contact model stays proprioceptive; drift is detected (map against proprioception) and the references fall back |
| [Khadiv et al., T-RO 2020](https://doi.org/10.1109/TRO.2020.2982584) | Terrain-Timed Steps (swing-time bound) | step timing bounded by the divergent dynamics of a biped with passive ankles | applied sideways to a tire, which makes no roll torque; used as a bound on single support (0.25-0.35 s), not as an online step-timing controller |
