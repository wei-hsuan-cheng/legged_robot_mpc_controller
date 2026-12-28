# Pineapple Contact Force IMM vs MuJoCo's Contact Wrench

Simulation result on `feat/contact_force_imm` in this repo (from `jazzy`) and in `legged_robot_state_estimator` (from `main`), 2026-12-28, since merged into this repo's `jazzy` and the estimator's `main`.
It measures the estimator's contact force IMM ([derivation](https://github.com/wei-hsuan-cheng/legged_robot_state_estimator/blob/main/docs/math/03_contact_force_imm.md)), the per-leg swing / stance / collision filter of [Zhou et al., arXiv 2504.17201](https://arxiv.org/abs/2504.17201) adapted to Pineapple's two wheel-legs, against the net contact wrench MuJoCo applies to each wheel.
The question: with the paper's noise values (its Table I), does the IMM recover each wheel's force and contact mode, and if not, which noise is wrong?


## Setup

| | |
| --- | --- |
| Robot and scene | Pineapple on [scene_gauntlet.xml](../../description/mujoco/robots/pineapple/scene_gauntlet.xml), `trot` gait, 0.25 m/s forward at height 0.36 m with a line hold, 45 s |
| Estimator | `humanoid_linear_kf` without LiDAR (mode 1) drives the MPC; the contact force IMM runs inside it on its base estimate and drives nothing |
| Ground truth | `left_wheel_contact` / `right_wheel_contact` sensors (mujoco_ros2_control): the force on each wheel body in world axes, its normal force and a contact flag above 2 N |
| Recording | `contact_force_broadcaster` (state_interfaces_broadcaster) publishes the sensors and the estimator's exported `contact_force.*` of the same controller tick, 1 kHz, about 46.5k ticks per run with none dropped |
| Frame | forces compared in the heading frame of the GT yaw: forward, lateral (left), vertical |
| GT mode | swing without contact; stance when the force lies in the estimator's stance cone ($\lVert f_{xy}\rVert \le 0.8 f_z$); collision otherwise |

One run per variant, each changing one thing from the one before.
Each run sets its values with `--set-estimator contactForce.<name>=<value>`:

| Parameter | Table I (estimator default) | V1 | V2 | V3 (Pineapple config) |
| --- | --- | --- | --- | --- |
| `momentumMeasurementStdDev` [N m s] | 0.01 | 0.001 | 0.001 | 0.001 |
| `momentumProcessNoise` [(N m)$^2$ s] | 0.1 | 0.0001 | 0.0001 | 0.0001 |
| `swingForceVariance` [N$^2$] | 25 | 25 | 900 | 900 |
| `smallForceVariance` [N$^2$] | 0.001 | 0.001 | 100 | 100 |
| `largeForceVariance` [N$^2$] | 200 | 200 | 10000 | 10000 |
| `minimumContactForce` [N] | 5 | 5 | 5 | 20 |

```bash
python3 tests/wb_id_walk_test.py --robot-name pineapple --scene scene_gauntlet.xml --mpc-rate 200 --axis vx \
  --speed 0.25 --hold 45 --ramp 0 --settle 1 --rest 2 --height 0.36 --minimum-height 0.14 \
  --source state_estimator --estimator humanoid_linear_kf --launch-arg lidar_odometry:=false --record-contact-forces \
  --gait-sequence '[[1, "trot"], [44.0, ""]]' --command-sequence '[[1, 0.25, 0, 0.36, 1], [44.0, 0, 0, 0.36]]' \
  --prefix <dir>/run [--set-estimator contactForce.<name>=<value> ...]
python3 tests/contact_force_report.py "<label>=<dir>" ... --out report.pdf
```


## Results

All four runs passed.

![Summary of the four runs](assets/contact_force_imm_summary.png)

Lift-off delays count the lift-offs the flag follows within 100 ms; with Table I and V1 a third to half of them are not followed at all.
Per-run statistics: [Table I](assets/contact_force_imm_table1.json), [V1](assets/contact_force_imm_v1.json), [V2](assets/contact_force_imm_v2.json), [V3](assets/contact_force_imm_v3.json).

### Table I

![Table I, force components](assets/contact_force_imm_table1_components.png)

![Table I, mode probabilities](assets/contact_force_imm_table1_modes.png)

In contact the estimate follows MuJoCo (median errors 2.5-3.7 N on a mean vertical load of 79 N) but misses the 2-5 ms touchdown impacts (forward -60 to -90 N, vertical up to 540 N).
In the air the quasi-static force (orange) swings between about -45 and +40 N while MuJoCo reads zero: it is the swinging leg's own acceleration (40 N on the 3.2 kg leg is about 12 m/s$^2$).
That force lies in the stance cone or the collision cone for most of the swing, so the IMM calls the wheel in contact 92 % of the time it is in the air.

Only the momentum tells a swinging leg from a loaded one: in the air the leg's momentum changes by $h\,u$, on the ground it does not.
Table I makes that channel blind at 1 kHz: $\omega_p = 10^{-4}$ per step is about 10 N m of torque-model error per tick, so the momentum a 40 N force would add in one tick is a fraction of its noise.
And its force variance $v_f = 10^{-3}$ N$^2$ pins every contact mode to the quasi-static force, so the momentum cannot correct it either.

### What each change did

- V1, momentum noises at simulation levels (0.3 N m per tick; the simulated joint velocities and torques are exact): the momentum now disagrees with any force pinned to the quasi-static value. The collision mode wins wherever the quasi-static force lies outside its cone, since its force is then free to follow the momentum: 18 % of stance and 42 % of the air. The force errors fall (contact RMSE by a third to a half, air RMSE from 26.5 to 11.5 N), but through the wrong mode, and the mean NIS rises to 13.6 of 7.
- V2, force variances from the measured quasi-static errors (~10 N in contact, ~30 N in the air, 100 N outside a cone): every contact mode can now leave the quasi-static force when the momentum disagrees. The touchdown impacts are tracked, the NIS falls to 7.3 (consistent), false collisions to 2.9 %, and air is recognized 67 % of the time; the rest of the air goes to stance and collision in equal parts.
- V3, no contact under 20 N (V2's remaining air ticks had small quasi-static forces inside a cone): air is recognized 96 % of the time and lift-off within 0.2 ms (median; p90 3 ms), and the contact flag is right on 98.3 % of the ticks, against 96.7 % for the gait schedule. The force errors do not change.

### V3

![V3, force components](assets/contact_force_imm_v3_components.png)

![V3, mode probabilities](assets/contact_force_imm_v3_modes.png)

### Main Workspace

The same trot with only `/root/ocs2_ros2_ws` sourced and no `--set-estimator`, so the noises come from [ros2_controllers.yaml](../../config/pineapple/ros2_controllers.yaml): the shipped launch reproduces V3 within run-to-run variation ([statistics](assets/contact_force_imm_ws_confirm.json)).

| | V3 | Main workspace |
| --- | --- | --- |
| contact flag right, per tick [%] | 98.3 | 98.5 |
| gait schedule right, per tick [%] | 96.7 | 96.9 |
| air recognized in the air [%] | 96.3 | 96.8 |
| median error in contact, forward / lateral / vertical [N] | 0.8 / 2.7 / 1.3 | 0.8 / 2.7 / 1.3 |
| RMSE in contact, forward / lateral / vertical [N] | 4.0 / 6.9 / 15.2 | 3.8 / 6.8 / 15.1 |
| lift-off delay, p90 [ms] | 3.0 | 1.2 |
| stance called collision [%] | 2.9 | 2.7 |
| mean NIS (7 dims) | 7.4 | 7.1 |


## Open Items

- Early touchdown: the flag often turns on 20-30 ms before MuJoCo's contact, when the stance torques start before the wheel lands (often as collision, P(collision) near 1 for those ticks).
- Mid-swing humps: P(contact) rises to 0.3-0.5 at the swing's +40 N quasi-static peak; under the 0.5 threshold, but little margin.
- Lateral bias: about 4 N in contact, mirrored between the wheels (left +4, right -4 N with Table I; median 2.7 N with V3). Possibly the contact point: the estimator puts it at the lowest point of the tire's mid-plane, while MuJoCo's tire collision mesh has a tread width, so a leaning tire may touch off the mid-plane.
- Collision is not exercised: GT collision is about 1 % of the ticks, brief impacts. A run into a step riser (e.g. `scene_steps.xml`) is the test for the collision mode.
- These noises are simulation values: on hardware, joint velocity and torque noise raise the momentum noise and weaken the swing/contact separation; retune them there.
