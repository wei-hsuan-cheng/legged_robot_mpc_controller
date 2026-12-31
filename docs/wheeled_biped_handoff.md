# Wheeled-Biped (Upkie) WB-ID MPC: Handoff

Branch `feat/wheeled_biped`, based on `jazzy` at `ae134c0`.
The original [implementation checklist](design_notes/wheeled_biped/wheeled_biped_first_step.md) and [research survey](design_notes/wheeled_biped/wheeled_biped_wb_id_mpc_survey.md) are preserved as working notes under [design_notes/wheeled_biped](design_notes/wheeled_biped/README.md), separate from the formal implementation documentation.
Update this file at each milestone.
The implemented equations, current weights, rolling-contact equalities and execution limits are collected in [Wheeled-Biped WB-ID MPC](wheeled_biped_whole_body_inverse_dynamics_mpc.md).

## Replacement User Recording

The current web GIF is derived from the user's `demo_videos/pineapple.mov`, not the instrumented run below.
The source is 2826x1452 and about 72.12 s; the full-resolution two-pass H.264 MP4 is 18,874,305 bytes.
The compressed copy is saved locally as `demo_videos/pineapple_compressed.mp4` and in iCloud Drive at `robotics_videos/mpc/legged_robot_mpc/pineapple_wb_id_mpc.mp4`; their SHA-256 checksums match.
The original recording is preserved and neither source nor compressed videos are committed.
The GIF replaces `legged_robot_mpc_controller/pineapple_gauntlet.gif` in the GIF repository and reorders the recorded side-by-side panes to RViz above MuJoCo.
Each pane is cropped to 1396x900 at y = 200 (MuJoCo x = 16, RViz x = 1430), retaining the robot throughout the inspected beginning, middle and end frames.
Each crop is scaled uniformly to 349x225 and side-padded to 400x225, so the stacked GIF is 400x450 like Upkie, without stretching or cutting off the robot.
The GIF runs at 10 fps and 2x recorded playback; page columns preserve matching image heights.
The README, About page and project page use a versioned image URL so the replaced binary is not hidden by an older cached GIF.
No simulations, MPC parameter edits or new controller benchmarks were performed for this media update.
The earlier telemetry and completion measurements below are historical evidence for that earlier automated run only.

## Earlier Pineapple Gauntlet Capture

The selected `operator_034_final` run cleared the original gauntlet's final stairs/drop at world x = 27.1 m and continued upright beyond 50 m.
The video window ends at x = 28.19 m; completion is checked from ground truth, not drifting wheel odometry.
It uses the shipped model/YAML, wheel KF feedback and a 200 Hz MPC target; no model, cost, constraint, estimator, solver or terrain settings changed.
The test harness enables automatic stand-up and 100 Hz tracking diagnostics in its temporary configuration.
The demo operator requests height 0.34 m and changes gait/speed from estimated x: wheel drive 0.4 m/s below 15.0 m, walk 0.18 below 17.4 m, wheel drive 0.32 below 20.7 m, then walk 0.25 m/s.
The existing estimated-state line-hold helper supplies yaw commands.
This is a selected operator-commanded demonstration, not autonomous terrain recognition or repeated robustness acceptance.
GT is only recorded for validation/rendering, not injected into the estimator, OCP or operator.
The selected clip has max absolute roll/pitch 0.262/0.419 rad and lateral displacement up to 0.714 m.
Over the complete 192 s trial (including later flat-ground walking), logged MPC rate averaged 186.3 Hz, minimum 117.7 Hz; solver exceptions and torque-window overruns stayed zero.
Metrics: [pineapple_gauntlet_demo.json](results/assets/pineapple_gauntlet_demo.json).

Earlier attempts are preserved locally: `walk_030` missed initial MPC readiness; `walk_030_r2` fell at x = 7.77 m; `mixed_025` fell at 15.71 m; `operator_034` stayed upright but stopped at 21.53 m; `operator_034_fast` fell at 16.33 m.
Do not relabel these as complete traversals: the generic harness's SUCCESS only means no sustained fall when its nominal scalar speed is zero.
The slower operator run showed several metres of estimated-x drift under wheel slip, so estimated progress is not proof of obstacle clearance.
Gait-switch timing, slip/odometry drift and repeated gauntlet completion remain open robustness questions.

All raw recordings, bags, replay states, per-run scripts, controller diagnostics and rendering intermediates stay under ignored `demo_videos/pineapple_gauntlet/` on the Mac.
The selected run's video covers simulation t = 4.081 to 111.292 s continuously, with no spliced resets or hidden sections.
RViz is replayed from its recorded TF/markers above MuJoCo replay of the same timestamps at 20 fps.
The existing `pineapple_video.rviz` camera is matched in MuJoCo: azimuth 146 degrees/elevation -17 degrees/distance 2 m/focal z offset -0.15 m.
Both rows retain the full 1280 px width and crop to 646 px height at y = 35; the 400x404 GIF matches the old wheel-drive demo's wider stacked framing, not the later sideways demo's tight 800x448 crop.
Only the web GIF is accelerated to 2x; the locally saved MP4/MOV are real-time playback.
`tests/mujoco_scene.py` gained only the `pineapple_gauntlet` render-fixture alias.
Final local video files: `demo_videos/pineapple_gauntlet/pineapple_gauntlet_rviz_mujoco.{mp4,mov}`, 1280x1292, 20 fps, 107.25 s.
The GIF repository asset is `legged_robot_mpc_controller/pineapple_gauntlet.gif`, 400x404, 53.6 s at 2x, about 14.6 MB.
The README and website keep one Pineapple GIF, beside Upkie at matching display height; the About page's three MPC GIFs also use aspect-ratio-proportional columns.
Validation: nine Pineapple model tests passed; scene-layout tests had 12 passes and four optional-xacro skips; the replay fixture matches the original scene's 589 geometries.
Both video and GIF decode cleanly; representative frames were visually checked.
Browser checks of the proposed markup with the live GitHub/site styles passed at widths 1280, 768 and 375 px; website image heights differ by less than one pixel and the README pair by less than two pixels.
All owned simulation, replay, RViz and isolated Xvfb processes were stopped after capture; other ROS processes were left alone.

## MPC Robustness to Modeling Errors (2026-11-25, milestones 1-6 done)

Branch `feat/model_error_robustness` in this repository and in `mujoco_ros2_control`, pushed.
Following Khazoom et al. (arXiv 2407.10789), the simulated plant gets modeling errors while the MPC keeps its nominal
model; full design, usage and results: [MPC Robustness to Modeling Errors](mpc_robustness.md).

- `mujoco_ros2_control`: `model_error.{hpp,cpp}`; the node reads `model_error_file` / `model_error_seed` /
  `model_error_report` and perturbs the compiled model in memory (inertia, joint friction, contact friction, ground
  friction patches through `mjSpec`), then `mj_setConst`. One nominal MJCF, no generated model files.
- This repository: `robot.launch.py` arguments `model_error_file`, `model_error_seed`, `model_error_report`;
  `tests/robustness_sweep.py` (seeded command set, sources expanded per level, k runs per point, resume, progress log,
  summary and plot); `config/robustness/upkie.yaml`; `tests/tuning/plot_robustness.py`; `tests/wb_id_walk_test.py`
  gained object entries with vy in `--command-sequence` and ends a run at once when the stand-up latches a fall.
- Delays: the hardware plugin's `set_delays` (sensing: joints, IMU, force-torque, body states; actuation: commands
  and servo gains; the servo keeps the live state) from the model-error file's `delay`; computation delay is the
  controller's new `ocs2.mpc.testObservationDelay` (the MPC plans from an older observation).
- `wb_id_walk_test.py --set` also accepts keys the controller declares but the robot YAML omits; the sweep records a
  run without a result as `HARNESS_ERROR` and leaves infrastructure failures out of the success rate.
- Scoring (fixed after the first matrix): the bring-up's tilt fault during the stand-up is a `FALL` labelled
  "stand-up" (it was a `STARTUP_ERROR` and excluded); a rejected stand-up handover is `STANDUP_FAULT` and counts; max
  tilt is taken from the command onset (it was the handover transient); a "success and tracking" rate (each commanded
  axis within half the command plus a floor) sits next to the paper's no-fall rate. Kept runs are re-scored on every
  invocation, so a metric change needs no new simulation.
- The full Upkie matrix (42 points x 10 runs of 20 s, about 3.3 h of simulation) is in `demo_videos/robustness/upkie/`
  (`summary.md`, `summary.json`, `robustness.png`); the plot is also `docs/results/assets/upkie_robustness.png`.
- Deferred onset: `onset: request` and `ramp: s` in the model-error map start the simulation on the nominal plant;
  the simulator's `~/apply_model_error` (std_srvs/Trigger) blends inertia, frictions and delays in over the ramp
  (`blend_model`, `mj_setConst` each step); `wb_id_walk_test.py --model-error-onset` calls it at the MPC takeover, and
  a sweep's `model_error_onset: {ramp: s}` adds both. This keeps Upkie's open-loop stand-up on the nominal plant.
- `config/model_error/template.yaml`: every entry, commented out (as shipped the zero-error case); `robot.launch.py
  model_error_file:=<name>` finds a file there (a new file needs a rebuild to be installed), or takes a path.
- Sweep runner: `extends:` (a sweep on top of another), `select:` / `--settings` by setting or source, `--widen W`
  (points whose 95 % interval is wider than W get twice the runs, same command set), `variants:` (solver overlays into
  `<output>/<variant>/`, `comparison.png` over a `baseline:` sweep); `plot_robustness.py` overlays several summaries.
- Errors from the takeover (`config/robustness/upkie_after_takeover.yaml`, 23 points, 250 runs, in
  `demo_videos/robustness/upkie_after_takeover/`; plot `docs/results/assets/upkie_robustness_after_takeover.png`):
  the MPC alone holds ±60 % inertia 10/10 at every level; joint friction 16 x 13/20; sensing delay 9/10 at 40 ms,
  0/10 at 60 ms; actuation delay 16/20 at 40 ms, 0/10 at 60 and 80 ms. The main sweep added computation 70 ms (10/10
  up, 1/10 tracked) and 20 runs at slippery -90/-95 % (15/20, 11/20). At the edges most falls come 1-2 s after a fast
  command steps to zero (braking).
- Milestone 6 (`config/robustness/upkie_solver.yaml`, 400 runs, `demo_videos/robustness/upkie_solver/`, plot
  `docs/results/assets/upkie_robustness_solver.png`): MPC rate 100 and 60 Hz, 2 SQP iterations, dt 0.01 and 0.04 s
  at the edge levels, same commands and error draws as the default's runs 0-9. Without a fall, of 80: default 72,
  97 Hz 71, 59 Hz 69 (40 ms sensing delay 3/10), 2 SQP iterations 75, dt 0.01 s 71, dt 0.04 s 78 (kept 6 of the
  default's failed runs, lost none, paired p 0.03; nominal yaw-rate error 0.31 against 0.21 rad/s).
- Rebuild `mujoco_ros2_control` and `legged_robot_mpc_controller` after pulling (new yaml-cpp dependency, new parameter).

| Milestone | Status |
| --- | --- |
| 1 Sweep harness, nominal baseline | Done: Upkie nominal 10/10 (k = 10 runs of 20 s, full command range), 186 Hz |
| 2 Simulator model-error loader | Done: report matches MuJoCo's compiled model to 4e-12; ±20 % draws, CoM shift and A + B >= C checked; ground friction patches (`mjSpec`, 400 patches, higher geom priority) |
| 3 Inertial errors | Done: ±10-60 %: 10, 10, 9, 8, 7, 5, 4 /10, every fall in the open-loop stand-up; switched on at the takeover 10/10 at every level, forward error 0.04 -> 0.14 m/s |
| 4 Joint friction, ground friction patches | Done: no effect up to 0.9 N m joint friction or ±90 % patches; 16 x (up to 1.7 N m): 13/20 from the takeover; slippery patches 15/20 at -90 %, 11/20 at -95 % |
| 5 Delays | Done: from the takeover sensing 10/10 to 30 ms, 9/10 at 40, 0/10 at 60 ms; actuation 10/10 to 20 ms, 16/20 at 40, 0/10 at 60 ms; computation 10/10 to 70 ms (tracking 7/10 from 20 ms, 1/10 at 70), 0/10 at 80 ms |
| 6 Solver effort and time step against error | Done: dt 0.04 s is the one change that helped (78/80 against 72/80, p 0.03); 59 Hz loses the 40 ms sensing delay; a second SQP iteration costs 4 Hz, no significant gain |
| 7 Combined errors, report | Pending |

Next: milestone 7 (combined random errors); dt 0.04 s over every level and more runs before changing the default.
The nominal controller turns about 0.2 rad/s slower than commanded (pre-existing).

## Shared Geometry File (2026-11-23)

Upkie's contact geometry is centralized in [`config/upkie/geometry.yaml`](../config/upkie/geometry.yaml) ([doc](upkie_geometry.md)): wheel radius 0.08 m, half width 0.022 m, tire centre $[0,0,-0.0312]$ m and axle $[0,0,1]$ in the wheel link, and the two knee housings (femur frame centre $[0,-0.17015,0.0700987]$ m, radius 0.05 m, half width 0.02685 m).
Each consumer reads it by path, like the stand-up plan and the posture table:

| Consumer | Path parameter / reader | Values taken from the file |
| --- | --- | --- |
| WB-ID MPC controller | `paths.geometryFile` | `ocs2.constraints.wheelContact.radius`/`axleAxis`, `ocs2.model.contactGeometry.frameTranslation` |
| Wheel-aware linear KF (`legged_robot_state_estimator`) | `geometryFile` | `wheel.radius`, `wheel.centerOffset`, `wheel.axleAxis` |
| Stand-up TO | `plan.py --geometry` (default the file), `config/upkie/upkie_geometry.py` | tire and knee-housing contacts |
| Posture table generator | `config/upkie/upkie_geometry.py` | tire radius |
| `tests/tuning/analyze_upkie_flight.py` | reads the file | tire radius |

The inline copies were removed from `ros2_controllers.yaml`; the controller and the KF refuse them next to the file, and fall back to inline values only without the path parameter (the humanoids).
Generated files record their geometry: the stand-up plan's `wheel_radius`, `wheel_half_width` and `knee_contacts`, and the posture table's `wheel_radius`; the controller refuses a stale file at configure.
The offline tools check the file against the MJCF collision tire (radius and width within 1 µm).
The TO model generator now exports only frame placements (`upkie_frames.casadi`), and `plan.py` applies the contact offsets from the file; the full contact model is bit-identical to the old one over 20 random states, and re-exporting the shipped plan from its saved solution reproduced it byte for byte apart from the new `wheel_radius` line.
The posture table is now generated with exactly 0.08 m (before, the MJCF prism circumradius 0.0800006 m), which moves its joints by at most 1.5e-5 rad.
After pulling, rebuild `legged_robot_state_estimator` (new `geometryFile`, yaml-cpp) and `legged_robot_mpc_controller`, and rerun `regenerate.sh setup` before planning, since older TO models baked the offsets in.
Tested in `ros_jazzy` (2026-11-23, both packages rebuilt, ROS domain 169), all passed:

| Test | Result |
| --- | --- |
| `regenerate.sh setup` (frames-only TO model, MJCF tire check via the file) | parity passed |
| `posture` / `check-posture` / `install-posture` | course SUCCESS; heights exact at 0.355/0.225/0.245 m, hip/knee within 0.004 rad of the table |
| Posture cycle test with the shipped files (3 cycles + fall) | PASS, fall latched; log shows the MPC and the KF loading `geometry.yaml` |
| `upkie_demo.py full` (stand-up + full course, wheel KF) | SUCCESS, min z 0.174 m, max pitch/roll 0.090/0.044 rad |
| `upkie_acceptance_suite.sh` (ground truth roll + brake, push recovery) | both SUCCESS |
| Inline `wheelContact.radius` (MPC) / `wheel.radius` (KF) next to the file | both refused at configure |
| Posture table without `wheel_radius` | refused at configure |
| Host tests (`test_upkie_geometry`, `_posture_table`, `_stand_up`, `_urdf`) | 13 passed |

`plan 1.5` in the container still exports (violation 1.5e-7, handover 3.9 s) but its final iterate moved by up to 0.015 rad and 0.17 Nm from the pre-change container run: the contact model's values are bit-identical, but its symbolic graph, and so the rounding of IPOPT's derivatives, differs, and the non-converged final iterate amplifies that (the Mac and container already differ by 0.043 rad); the shipped plan was re-exported from its saved solution, not re-solved.

## Posture Table File (2026-11-23)

The posture-by-height table moved out of `ros2_controllers.yaml` into `config/upkie/posture_table.yaml`, referenced by the new parameter `ocs2.reference.postureTableFile` (`$(find-pkg-share legged_robot_mpc_controller)/config/upkie/posture_table.yaml`), the same pattern as `bringUp.standUpTrajectoryFile`.
The controller loads it at configure, checks `joint_names` against `robot.jointNames`, one row per height and finite values, and refuses inline `postureHeights`/`postureJointStates` next to the file; inline arrays still work without the file.
`compute_posture_table.py` now writes that file (`--output`), and its default grid (0.125-0.355 m, 0.01 m) reproduces the shipped table; the generated file equals the old inline arrays exactly, so behavior is unchanged.
Each row is the balanced symmetric posture of its height: trunk level, tire centers at the wheel radius, whole-robot CoM above the tire centers along the heading (equations in [Upkie posture control, Posture Table](upkie_posture_control.md#posture-table)).
`regenerate.sh` moved from `config/upkie/stand_up_to/` to `config/upkie/` and gained the posture commands; the stand-up commands are unchanged:

```bash
S=/root/src/mpc/legged_robot_mpc_controller/config/upkie/regenerate.sh   # in ros_jazzy; setup once per container
bash $S posture            # demo_videos/upkie_posture_table/candidate.yaml (optional MIN MAX STEP)
bash $S check-posture      # course demo with the candidate: height test, ramps, uneven field, height steps
bash $S install-posture    # after SUCCESS: config/upkie/posture_table.yaml; restart the launch
```

Both offline assets now follow the same pattern:

| | Stand-up | Posture table |
| --- | --- | --- |
| Shipped file | `config/upkie/stand_up_trajectory.yaml` | `config/upkie/posture_table.yaml` |
| Controller parameter | `bringUp.standUpTrajectoryFile` | `ocs2.reference.postureTableFile` |
| Generator | `config/upkie/stand_up_to/plan.py` (CasADi/IPOPT TO) | `config/upkie/compute_posture_table.py` (Newton per height) |
| Generate | `bash $S plan MAX` | `bash $S posture [MIN MAX STEP]` |
| Check in MuJoCo | `bash $S check MAX` (3 cycles + fall) | `bash $S check-posture` (course demo) |
| Install | `bash $S install MAX` | `bash $S install-posture` |
| Candidates | `demo_videos/upkie_stand_up_tune/` | `demo_videos/upkie_posture_table/` |

`tests/upkie_demo.py` gained `--set KEY=JSON` (passed to `wb_id_walk_test.py`), and `tests/tuning/evaluate_upkie_run.py` reads the table from the file.
New host test `tests/test_upkie_posture_table.py`: file referenced, coverage of min/max/sit-down heights, symmetry, and (with Python MuJoCo) generator reproduction.
Container test (2026-11-23): `posture` generated the file (identical to the Mac output and to the old inline arrays), the single-package Release build passed (2 min, no new warnings), `check-posture` succeeded in 77 s with measured heights equal to the commands (0.355, 0.225, 0.245 m) and hip/knee within 0.004 rad of the table at the end of each plateau, a default stand-up loaded the file through `$(find-pkg-share)` and succeeded, and `install-posture` passed its guard.
After pulling, rebuild the package once (the C++ loader changed, and the symlink install needs a link for the new `posture_table.yaml`): `colcon build --symlink-install --packages-select legged_robot_mpc_controller --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release`; the `ros_jazzy` workspace is already rebuilt.
Host: `tests/test_upkie_posture_table.py` (3) and `tests/test_upkie_stand_up.py` (4) pass; `evaluate_upkie_run.py` works on new runs and on older runs with inline arrays.

## Tuning the Stand-up Duration (2026-11-22)

The stand-up speed has one knob, `config/upkie/stand_up_to/plan.py --phase-seconds MIN MAX`: each of the three contact phases lasts MAX seconds, MPC warm-up starts at 2.2 MAX and the handover is at 2.6 MAX (3.9 s for the shipped 1.5).
The whole loop (TO, MuJoCo check, install) runs in `ros_jazzy` through `config/upkie/regenerate.sh`; the TO has its own venv in the container at `/root/upkie_stand_up`.
Full explanation: [Upkie contact-aware stand-up, Tuning the Duration and Regenerating](upkie_stand_up_optimization.md#tuning-the-duration-and-regenerating).

```bash
ssh parallels@10.211.55.17
docker exec -it ros_jazzy bash
S=/root/src/mpc/legged_robot_mpc_controller/config/upkie/regenerate.sh
bash $S setup          # once per container (apt python3-venv, venv, C++ model, parity check), about 3.5 min
bash $S plan 1.2       # demo_videos/upkie_stand_up_tune/candidate_1.2.yaml, about 2 min
bash $S check 1.2      # 3 stand/drive/sit cycles + forced fall in MuJoCo with the candidate
bash $S install 1.2    # after SUCCESS: shipped YAML + seed; restart the launch, no build
```

Undo an install with `git checkout config/upkie/stand_up_trajectory.yaml config/upkie/stand_up_to/seed.json`.
When shipping a new MAX, also change the `--phase-seconds` default in `plan.py` and the quoted 3.9 s in `ros2_controllers.yaml`, `README.md` and the Upkie docs.
`setup` and `plan` clear the ROS `PYTHONPATH`/`LD_LIBRARY_PATH` (Jazzy's pinocchio would shadow the venv's); `check` runs from `/root/ocs2_ros2_ws`, where the CppAD cache lives, on ROS domain 169.
The venv and model take 1.0 GB of the VM disk (97% full afterwards, 2.3 GB free); `rm -rf /root/upkie_stand_up` removes them, and a recreated container needs `setup` again.
Making `python3-venv` permanent would need one line in the `ros2_docker` Dockerfile; that repository is unchanged.

Container test (2026-11-22): `setup` passed the parity check; `plan 1.2` and `plan 1.5` exported in about 1 min 45 s each, run in parallel.
`check 1.2` and `check 1.5` each passed twice (3 cycles plus fall latch, about 80 s per check).
Tilt in the first second of MPC, per stand-up: 0.024-0.074 rad for 1.2 s, 0.014-0.050 rad for the container 1.5 s plan (the shipped plan's Mac runs: 0.013-0.044 rad); 0.006 rad or less afterwards for all.
So the 1.2 s plan is usable but hands over with about 1.5 times the tilt; it is an early retained iterate (82), not a refined one.
`install 1.2` wrote the YAML and seed correctly and was reverted (the shipped plan is unchanged); `install` without a passing check refuses.
`MIN=1 SEED=<a86b26d seed> plan 5` reproduces the old 13 s YAML within 1.4e-6, and the step-5 stand-up recording plus analyzer run in the container venv.
Next, if a shorter stand-up is wanted: improve the retained-iterate choice (for example the last feasible iterate, or more iterations) and compare handover tilt with `check`, one change at a time.
The 1.2 s container plan equals the Mac one within 2e-6 (both retain iteration 82).
The default 1.5 s plan differs between the Mac and the container by up to 0.043 rad and 0.3 Nm: it is the final iterate after 1000 non-converged IPOPT iterations, which amplifies floating-point differences between platforms; each platform is repeatable.

Earlier Mac-side checks of the same TO: the default regeneration is bit-identical, and `--phase-seconds 1 5` with the `a86b26d` seed reproduces the old 13 s YAML within 2e-6.
The 1.2 s solve first refused to export: IPOPT oscillates at its 1000-iteration limit, and the final iterate had 2.3e-5 violation although iteration 975 had 2.8e-7.
`plan.py` now exports the lowest-cost iterate with at most 1e-6 violation when the final one exceeds 1e-5, and records it as `retained_iteration`; when the final iterate is feasible nothing changes.
With that, 1.2 s (iteration 82, handover 3.12 s) and 2.0 s (iteration 43, handover 5.2 s) export, and their limit usage lies between the neighboring plans (table in the doc).

## Faster Contact-Aware Stand-up (2026-11-22)

The contact-aware stand-up now hands over to MPC at 3.9 s instead of 13 s, with the same motion sequence (trunk upright on knees and wheels, left knee released, right knee released, rise).
Cause of the old duration: the three phase durations are TO decision variables, and the running cost is integrated over time, so the optimum sat on the 5 s upper bound in every phase while using at most 26% of the velocity bounds and 35% of the actuator bounds.
Change: `plan.py --phase-seconds MIN MAX` (default 0.5 1.5) replaces the hard-coded 1-5 s bounds; the seed's node rates are rescaled to the new duration; `seed.json` and `stand_up_trajectory.yaml` hold the new 1.5 s solution (IPOPT iteration limit, 1.0e-7 constraint violation).
Nothing else in the TO, the feedback export, the controller or the MPC changed; the demo captions now describe this motion instead of the old push-off.
Acceptance (estimated state, synthetic joystick): 2 stand-up demos, 5 stand/drive/sit cycles plus fall latch, 3 turning cycles and 2 full course runs pass; stand-up unit tests pass (2 in the container, all 4 on the host).
Peak wheel effort 0.63 Nm (unchanged), no saturation, knee clearance 137 mm at handover, the most forward pitch at the second knee release -0.29 rad (was -0.20), tilt in the first second of MPC 0.013-0.024 rad (was 0.009-0.011).
A 1.0 s-phase plan (2.6 s) also passed 3 cycles but with less margin; a 2.0 s cap did not reach export feasibility within 1000 IPOPT iterations (since fixed by the retained-iterate fallback above).
Details, table and plot: [Upkie contact-aware stand-up, Shorter Phases](upkie_stand_up_optimization.md#shorter-phases); runs, solutions and the before/after video are in ignored `demo_videos/upkie_fast_standup/`.

## Larger-Wheel Gentle Stand-up Investigation (2026-11-22, Codex)

### Current Checkpoint

The 80 mm-wheel default now uses offline full-body inverse-dynamics TO with both knee housings and both wheels, followed by finite-horizon state feedback and guarded transfer to unchanged locomotion MPC.
The approximately 13 s rise is intentionally slower than the old push-off; wheel-only MPC starts at approximately 11 s only after sustained proprioceptive knee clearance.
The source generator is in `config/upkie/stand_up_to/`; the shipped asset is `config/upkie/stand_up_trajectory.yaml`, and the full equations, primary references, build/regeneration steps and measured limits are in [Upkie contact-aware stand-up](upkie_stand_up_optimization.md).
The first estimated-state ROS run passes, followed by three synthetic-joystick stand/drive/sit cycles (maximum locomotion tilt 0.0091 rad).
A fresh source/seed regeneration passes another three cycles with turning between stands (maximum locomotion tilt 0.0139 rad), exercising world-heading/XY and unwrapped-wheel re-anchoring.
The measured stand-up starting headings in that run are approximately -179.9, -169.2 and -157.7 degrees, not merely a commanded-but-unobserved turn.
The default-file 0.2 m/s drive/stop test passes, with approximately 0.189 m/s measured forward speed.
The default direct-service cycle plus a second stand and forced-fall regression passes: Fallen stays latched and stand-up, sit-down and toggle requests are all refused afterward.
The first recorded comparison over playback plus 3 s of MPC shows peak wheel speed 64.5 -> 3.8 rad/s, torque RMS 0.914 -> 0.098 Nm, saturation samples 15% -> 0%, wheel-center X range 0.70 -> 0.092 m and tire/femur penetration 6.3 -> 0 mm.
Those windows have different durations (0.67 versus 13.05 s including blend), so RMS is not an equal-time energy comparison.
Measured knee clearance at locomotion entry is approximately 135 mm, and reconstructed maximum wheel clearance is approximately 0.083 mm rather than the baseline's 148 mm.
The final optional tracking/guard controller builds in Release; native MPC costs/constraints, solver parameters, wheel geometry, estimator and low-level locomotion gains are unchanged.
The offline C++ Pinocchio/CasADi model generator builds, and its five-state 3D dynamics/CoM parity check against MuJoCo passes.
The final ROS Release build passes in 1 min 53 s; pre-existing warnings only.
GUI/launch/startup/data checks under isolated Xvfb/DDS pass: 21 passed, 2 optional Python-MuJoCo checks skipped in the container; all 4 stand-up/data checks pass separately on the host with MuJoCo installed.
All owned robot launches and test processes are stopped; the user can run the normal GUI or joystick launch without a temporary trajectory override.
The optimizer may retain a constraint-feasible iteration-limited result; the accepted source regeneration has approximately 1.04e-7 maximum constraint violation, not a claimed optimality certificate.
Plots/metrics are preserved in `docs/results/assets/upkie_r80_stand_up.*`; native replay/log evidence and the visually inspected MP4 are in ignored `demo_videos/codex_r80_gentle/` (`wb_id_to_ros*`, `wb_id_to_repeated*`, `wb_id_to_yaw_cycles*`, `default_to_drive*`).
No commit or push has been made for this task.
Suggested commit message: `feat(upkie): add contact-aware WB-ID stand-up optimization and feedback`.

Remaining work: validate unknown/sloped support during stand-up, measured contact-load guards, unexpected contact switches, shorter optimized phase durations and physical hardware/model calibration.
The current knee-clearance guard infers a flat wheel support plane from FK; it is not a normal-force measurement.
The stand-up tracker is not a permanent balance controller: the tested late terminal hold loses stability, so the mandatory transfer occurs earlier while both knees are clear and motion is quiet.
The existing hardware-validation blockers and missing automatic fall recovery still apply.

### Investigation History

Work is on `feat/upkie_large_wheels`, starting from `1d6aeb7`, with a clean worktree.
The user requests a gentler, more repeatable stand-up for the 80 mm wheels and explicitly asks to preserve the working locomotion MPC settings.
The supplied evidence is `demo_videos/upkie_r80_full/`, including the MP4, replay, command/state tracking CSV and solver log.
Initial visual inspection confirms a pronounced catch with asymmetric leg motion after the supported push-off, rather than a quiet rise.
The current offline search scores knee lift-off (CoM capture proxy, pitch/rate, slip, tilt, self-contact and saturation), but does not score the full catch or wheel travel/speed.
The runtime blend currently multiplies the MPC velocity by the blend fraction, starting at zero rather than the playback's nonzero final velocity; this is a potential handover discontinuity to quantify, not yet a proven cause.
No locomotion cost, constraint, estimator or wheel geometry changes are planned.
References being checked are Ascento's discrete stand-up phases (Klemm et al., [Section IV-C](https://arxiv.org/html/2005.11435v1)) and its later contact-aware trajectory optimization ([author publication page](https://marco-tognon-robotics.com/content/non-smooth-trajectory-optimization-wheeled-balancing-robots-contact-switches-and-impacts)).
These motivate contact-aware offline motion and a low-energy balancing handover; this does not claim to reproduce Ascento's optimizer.
Next: audit CoM velocity and contact measurements, quantify baseline wheel travel/effort, search a smoother transfer and validate repeated estimated-state stand/sit cycles plus unchanged driving.
The offline audit found a concrete bug: `Rollout.divergent_component()` reads `data.subtree_linvel` without calling `mj_subtreeVel`; the value stays zero in the planner.
For the shipped 80 mm plan at lift-off, the recorded CoM velocity is incorrectly zero, whereas `mj_jacSubtreeCom * qvel` gives approximately -0.60 m/s along world x.
The reported capture proxy of -0.029 m therefore does not describe the actual moving CoM, so the existing search can reward a poor MPC handover.
This is an offline planning bug, not a locomotion MPC or estimator change.
The baseline ROS estimated-state stand-up has been started in isolated domain 171; no operator launch was running when it started.
The user clarified that both knee housings and wheels support idle, and the wheel-only WB-ID contact model must not be used to explain that phase.
The offline planner already rolls out full MuJoCo collision/contact dynamics with those knee geoms, unlike the wheel-only MPC; preserve this distinction and do not replace it with a wheel-only quasi-static assumption.
The intended handover must have sustained unloaded/clear knees, and final validation must include real estimated-state playback, not only optimizer terminal metrics.
The fresh baseline passed but still has 0.235 rad peak pitch and 0.109 rad peak roll after MPC takeover; files are preserved in `demo_videos/codex_r80_gentle/codex_r80_baseline*`.
The first three-stage candidate search stayed knee-supported and did not find a valid handover; it is rejected and has not replaced the shipped plan.
An early low-wheel-speed transfer candidate found at a coarser 1 ms offline step failed in ROS before its scheduled handover (`transfer_ros*`); it is rejected.
Its knee unloading time changed markedly at the production 0.5 ms step, exposing contact chatter/timestep sensitivity rather than a reliable gentle transfer.
All further candidate searches use the production step and continuous knee-unloading detection; the knee-support phase and post-lift settling must both be validated.
Detailed baseline analysis (`baseline_metrics.json/png` in the same evidence folder) found a 64.5 rad/s peak wheel speed, 0.70 m wheel-center range, 15% wheel-torque saturation samples and a 0.148 m peak wheel clearance during playback plus the first 3 s of MPC.
The minimum reconstructed knee clearance at locomotion entry was approximately -0.04 mm: scheduled handover alone does not establish a robust clearance margin.
These are analysis-only ground-truth/reconstructed-geometry metrics, not extra inputs to control.
The playback velocity and servo-gain handover now interpolate continuously instead of zeroing the playback velocity and switching gains at the first blend tick.
This controller-only change built successfully in Release (2 min 7 s); pre-existing warnings only.
No locomotion Q/R, limits, solver settings or wheel contact equations changed.
The first production-step corrected-CoM candidate plus continuous blend passes estimated-state ROS stand-up (`liftoff_ros*`).
Compared over playback plus the first 3 s of MPC: peak wheel speed 64.5 -> 41.7 rad/s, wheel-center range 0.70 -> 0.37 m, maximum wheel clearance 148 -> 7.5 mm.
Post-takeover pitch/roll peaks improve from 0.235/0.109 to 0.094/0.063 rad; these are a single pair, not a repeatability claim.
Knee clearance at locomotion entry is only 2.3 mm, and the catch is still not sufficiently quiet; the shipped trajectory has not been replaced.
The next candidate will include a post-lift balance/settle segment in the offline full-contact rollout before handing over to unchanged MPC.
The raw finite-difference direct-shooting trial stalled with extremely noisy derivatives around contact switches; its terminal state was not acceptable, so it is rejected rather than exported.
The next search includes attitude/rate feedback in the stand-up-only rollout, with actuator limits and the same knee/ground collisions; locomotion MPC is still unchanged.
Simple stand-up attitude-feedback candidates did not yield an acceptable catch, so none of those gains or fields were applied to the runtime controller.
A further concrete repeatability issue was found in sit-down: it changed the idle servo target from the spawn target to the plan's settled measured angles while retaining zero feedforward, causing a second static sag.
Sit-down now returns to the original activation idle targets, preserving the initial supported equilibrium instead of changing it between cycles; the planner's long-idle check was updated accordingly.
A full-contact covariance-adapting search with explicit final knee-clearance acceptance is still running offline; unsupported or knee-supported terminal states are not accepted merely because their wheel speed is small.
That symmetric three-stage search did not produce an acceptable settled trajectory and was stopped; no generated candidate was installed.
The larger-lean transfer passes ROS but is rejected as the preferred result because it still lifts a wheel about 15 cm, despite reducing its peak spin to about 30 rad/s.
A ground-truth-driven comparison of the low-speed lift-off candidate still reaches about 40.5 rad/s, so the remaining catch is not explained solely by the state estimator.
The stand-up analysis now aligns takeover from the controller's timestamped phase telemetry, not the harness's queued-odometry `takeover_time`; the latter lagged the log transition in one trial.
A separate quasi-static, contact-load-aware candidate has now found feasible one-knee-at-a-time configurations with nonnegative wheel/knee loads and actuator bounds, reaching wheel-only support without assuming both knees disappear together.
It temporarily staggers the legs, then will align them before MPC takeover; this is static feasibility only, not yet a successful dynamic playback.
During this prototype, wheel axle directions must come from the wheel-link frame, not compiled mesh principal axes; the latter created a false asymmetric clearance in an early discarded prototype.
No such mesh-axis change was made to runtime MPC, whose contact-frame axle convention is already correct.
The sequential quasi-static prototype now includes both knee contacts explicitly, nonnegative vertical support loads, whole-robot CoM moment balance and gravity/actuator bounds; it can reach a quiet, upright wheel-only configuration in static optimization.
Pure playback of that path still fails dynamically near the first knee release, so static feasibility is explicitly not accepted as a successful stand-up.
The prototype also exposed practical requirements: unloaded wheels must not receive the same attitude-correction torque as loaded wheels, and slow desired wheel rolling must overcome the model's 0.1 Nm joint friction rather than relying on 0.05 Nm/(rad/s) damping alone.
Stand-up-only higher joint tracking gains, friction compensation and load-weighted attitude tracking are being tested offline; none have been added to the runtime controller or shipped trajectory yet.
Temporary prototype sources are `/tmp/codex_upkie_static_path.py` and `/tmp/codex_upkie_static_playback.py`; result JSON files use `/tmp/codex_r80_static_*`.
Other rejected optimizer prototypes use `/tmp/codex_upkie_*search.py` and are not repository dependencies.
The new CoM-velocity regression and the updated trajectory-export mock pass, along with the existing shipped-trajectory contract (3 offline tests, no skips).
An additional stand-up-only inverse-dynamics QP prototype was tested outside the repository (`/tmp/codex_upkie_stand_wbc.py`), with four modeled contacts (both knees and wheels), nonnegative friction-limited forces and hard actuator bounds.
It has not passed: soft contact-acceleration tracking can admit support inconsistent with the actual contacts, and imposing all contact accelerations exactly can become infeasible during unloading.
No QP runtime code or new dependency has been installed; this result reinforces that a feasible static CoM path alone is not a validated contact-transition controller.
The full-contact corrected lift-off candidate is now entering repeated ROS stand/drive/sit acceptance using the existing controller, before considering it as an incremental checkpoint.
That acceptance passed two complete cycles but fell about 3.7 s after the third takeover, so the candidate is not installed as a robust replacement.
The early catches show large wheel-rolling/base-dynamics equality violations, and the startup path currently prewarms the wheel-only MPC on measured knee-supported states; this initialization mismatch is under investigation rather than attributed only to trajectory tuning.
The user now explicitly approves prototyping an offline WB-ID trajectory optimization with knee and wheel contacts.
The new prototype will use Pinocchio/CasADi automatic differentiation and an NLP solver, following Pinocchio's official `casadi-rnea` scalar conversion example, with contact phase/friction/actuator constraints; no hand-written rigid-body dynamics or finite-difference RNEA gradient is intended.
The system Python Pinocchio package lacks `pinocchio.casadi`; a temporary host-only environment now contains CasADi and Pinocchio for a C++ symbolic-function generator, without changing the runtime ROS dependencies.
The C++ Pinocchio/CasADi RNEA/FK generator builds successfully in `/tmp/codex_upkie_to_build`; its dynamic generalized forces match MuJoCo to about 1.5e-8 and its CoM to about 2.1e-10 m on four random sagittal states, with matching 0.005 joint armature.
The first successful offline WB-ID NLP uses full robot inertias projected onto symmetric sagittal motion, with paired knee/wheel forces, exact wheel-rolling coordinate elimination, knee rolling during support, friction bounds and torque bounds.
It is not a full 3D contact-implicit planner: left/right release is simultaneous and the contact phases are prescribed, while their durations are optimized.
IPOPT reaches an optimal solution with approximately 1.1e-8 maximum constraint violation in about 1.1 s of solve time (symbolic construction excluded).
Open-loop playback of the first dynamic solution does not pass full MuJoCo, so it has not been installed; accurate inverse dynamics alone does not stabilize the underactuated contact transfer.
A stand-up-only finite-horizon LQR tracking prototype uses exact CasADi derivatives of the constrained inverse dynamics; the initial fast trajectory still fails, so a slower solution with wheel-torque reserve and stronger pitch-rate penalties is now being checked.
These TO/LQR prototypes remain in `/tmp/codex_upkie_to*.py`; no production TO trajectory, tracking gains or new runtime dependency has been applied yet.
The slower symmetric prototype tracks the knee-supported part accurately, but still fails at simultaneous knee release; reducing permitted folding speed and reserving wheel torque makes that prescribed symmetric path infeasible rather than producing a valid gentle motion.
A full 3D sequential prototype now optimizes all base/joint coordinates, accelerations, six actuator torques and four contact forces, with phases both knees -> right knee -> wheels only.
Its first thin-wheel solution reaches approximately 3.6e-7 constraint violation, peak wheel speeds below 0.9 rad/s and peak wheel torques below 0.33 Nm, with 15 s total duration.
It reached the iteration limit, so this is a nearly feasible optimizer candidate, not a converged/validated stand-up.
Finite width must be included when optimizing body roll: the simulator's tire collision is a 44 mm-wide prism, and the two knee housings together span a 53.7 mm-wide cylinder, whereas a thin-disk support point ignores the lower axial edge.
The sequential prototype is now checking a differentiable finite-width support approximation and an exact-Hessian solve, followed by a finite-horizon full-state tracking prototype; the working locomotion MPC remains unchanged.
The finite-width sequential candidate plus full-state finite-horizon LQR now tracks the complete knee-to-wheel transfer in full MuJoCo and reaches 0.178 m height with pitch -0.051 rad at 13 s.
Over the supported stand-up through 13 s, measured peak wheel speed is 1.29 rad/s and wheel torque RMS is 0.098 Nm, with 0.15 m base-x range; this is an offline physics/tracking result, not ROS acceptance.
The prototype tracker loses stability during a later terminal hold after 15 s, so it is not used as a long-term balance controller; the intended transition is to the existing MPC at 13 s after both knees have been clear for several seconds.
The native controller now accepts optional sampled state/LQR feedback, re-anchors world yaw/XY and free wheel angles each cycle, and delays the wheel-only MPC until a configured wheel-only interval.
A proprioceptive FK guard checks knee clearance relative to the two wheel support heights for a sustained interval; it is a flat-ground geometry check, not a measured normal-force guarantee.
Planned feedforward and servo gains blend continuously into unchanged MPC, and the original idle servo target is retained between cycles.
The optional feedback/guard path builds successfully in Release (1 min 57 s); existing compiler warnings only.
First estimated-state ROS acceptance is now running against `demo_videos/codex_r80_gentle/wb_id_to_trajectory.yaml`; the shipped trajectory and MPC configuration remain unchanged pending that result.


## Demo Video Pipeline (2026-11-15, Claude)

`tests/upkie_demo.py full` is one run from the kneeling spawn: stand-up, drive along the course line over the uneven field and the full-width ramp, stop at the far edge of the middle step and spin across its 1 cm edge at 180 deg/s while the height goes max, min, max, min, default, turn back to the line, cross the 10 cm one-wheel ramp, stop.
`tests/upkie_demo_video.sh` turns it into a two-row video, RViz on top (estimated state, MPC optimized trajectory, future ghosts) and MuJoCo below, with the same camera and field of view and frames matched by sim time.
Nothing is filmed live: the run is headless and logged, and both rows are rendered afterwards.

1. `record`, in the container: the harness runs the demo with the wheel KF in control and writes the GT base pose and joint angles at 100 Hz (`run_replay.json`) and the captions (`run_labels.json`); a `ros2 bag` records `/tf`, `/tf_static`, `/robot_description` and the `/performance_visualization` markers alongside.
2. Still `record`: [`render_rviz_replay.py`](../tests/tuning/render_rviz_replay.py) starts RViz with [`upkie_video.rviz`](../config/rviz/upkie_video.rviz) (a side camera following `base`) and, for every video frame, publishes that sim time's `/clock`, base TF and markers, drives a local `robot_state_publisher` with the replay's joint angles, waits for RViz to draw and screenshots its 1280x720 render area with `xwd`.
   The recorded link TF is not used because `robot_state_publisher` throttles it to 20 Hz, which visibly lags the legs during the spin.
3. `render`, on the host: [`render_upkie_video.py`](../tests/tuning/render_upkie_video.py) `--rviz-frames` replays the run in MuJoCo 3.13 with the same camera (focal point 0.1 m below the base, 1.6 m, 14 degrees down, from world -y, vertical FoV 45 degrees as in RViz), stacks it under the RViz frame of the same index, and writes the captioned and the clean video.

Everything lands in the git-ignored `demo_videos/NAME/`; the repository is the same folder on the host and in the container.
Timing: run about 8 min, RViz capture about 7 min (its window shows on the VM desktop; keep it uncovered), render about 4 min.
The stop on the step is timed (`FULL_STOP_ON_STEP` in `upkie_demo.py`), not position-triggered; the robot's progress repeated within about 2 cm between runs.
Measured in the recorded run: 8 wheel crossings of the edge, 1.83 turns at 1.5 rad/s mean (3.28 turns at 2.75 rad/s on the flat step top), up to 0.5 m sideways drift, roll at most 0.048 rad, the second "min" height reached 0.27 m instead of 0.22 m while crossing the edge.

### Reproduce the demo and the video

One-time setup on the Mac, for the renderer (MuJoCo must be 3.13, the version the simulator links):

```bash
python3 -m venv ~/.venvs/upkie_render
~/.venvs/upkie_render/bin/pip install mujoco==3.13.0 numpy pillow
which ffmpeg || brew install ffmpeg
```

1. Record, in the VM (about 15 min). The RViz window appears on the VM desktop during the capture and the screenshots take whatever is on screen there, so keep it uncovered:

   ```bash
   docker exec -it ros_jazzy bash
   /root/src/mpc/legged_robot_mpc_controller/tests/upkie_demo_video.sh record upkie_course
   ```

2. Render, on the Mac (about 4 min):

   ```bash
   cd ~/src/mpc/legged_robot_mpc_controller
   PYTHON=~/.venvs/upkie_render/bin/python tests/upkie_demo_video.sh render upkie_course
   open demo_videos/upkie_course
   ```

`upkie_course` is the folder name under `demo_videos/`; use another to keep several takes.
It holds `run.json` (verdict and metrics), `run_replay.json`, `run_labels.json`, `run.out` (harness log), `bag/` and `bag.log`, `rviz/` (frames, about 270 MB, and `rviz.log`), `upkie_course.mp4` (captions) and `upkie_course_clean.mp4` (3D only).
`record` exits with the demo's status, nonzero when the robot fell; it still captures RViz as long as the MPC took over.

What to change:

| What | Where |
| --- | --- |
| Demo timing: stop at the step edge, seconds per height step, turn-back and finish durations | `FULL_STOP_ON_STEP` (17.0 s after the MPC takes over), `FULL_SPIN_HEIGHT_SECONDS`, `FULL_REALIGN_SECONDS`, `FULL_FINISH_SECONDS` in `tests/upkie_demo.py` |
| Course | `config/terrains/upkie/course_params.yaml`, then `python3 description/mujoco/terrains/generate_upkie_course.py` |
| Camera (must match in both) | `config/rviz/upkie_video.rviz` (Orbit Distance, Pitch, Focal Point Z) and `FOLLOW_Z`, `FOLLOW_DISTANCE`, `FOLLOW_ELEVATION` in `tests/tuning/render_upkie_video.py` |
| RViz content and colors | the displays and Background Color in `config/rviz/upkie_video.rviz` |

Known issue: RViz shows the robot model in plain white for the first frames (about 3 s in the 2026-11-15 take, frame 93) before its materials appear.
Trim it afterwards from the first colored frame, the same for both videos so the rows stay in sync:

```bash
ffmpeg -i demo_videos/upkie_course/upkie_course.mp4 -vf "trim=start_frame=93,setpts=PTS-STARTPTS" \
  -c:v libx264 -crf 20 -pix_fmt yuv420p demo_videos/upkie_course/upkie_course_trim.mp4
```


## Default Bring-up: Kneeling Spawn, Stand-up, Linear KF (2026-11-15, Claude)

A plain `ros2 launch legged_robot_mpc_controller robot.launch.py robot_name:=upkie mpc_freq:=200` now spawns Upkie kneeling, initialises the linear KF there, plays the planned stand-up and hands over to the MPC, with no ground truth in control.
`config/upkie/initial_pose.yaml` is the kneeling idle pose (the former `initial_pose_idle.yaml`; the standing pose file is gone, its joint values remain the YAML's `defaultJointState`), and the Upkie YAML sets `bringUp.standUpTrajectoryFile` to `$(find-pkg-share legged_robot_mpc_controller)/config/upkie/stand_up_trajectory.yaml`.
The launch file is unchanged; `floating_base_source` and `floating_base_estimator` already defaulted to `state_estimator` and `humanoid_linear_kf`.
Scripts no longer pass the stand-up arguments; `upkie_acceptance_suite.sh` now starts kneeling too, with `--minimum-height 0.05` for the catch at about 0.09 m.
Verified with a plain headless launch: kneeling spawn at 0.1346 m, idle, standing up, blend, locomotion, standing at 0.300 m on the estimate, MPC about 190 Hz; `tests/test_robot_launch.py` covers the defaults.


## Estimator Note and H2 Regression (2026-11-15, Claude)

[Wheeled-biped state estimation](wheeled_biped_state_estimation.md) derives the wheel-aware linear KF with code line references, its steady-state gains and its differences from Cheetah 3, legged_control and Hosseini et al.

H2 regression with the shared code of this branch: `humanoid_linear_kf` in control, the uneven field without the ramp, vx 0.2 m/s, the 2026-10-31 `nonuniform_1031/final_linear/balanced_rough_1` protocol and scene, unchanged H2 YAML.
The baseline predates H2's switch from the walk to the trot ladder (`ae134c0`), so the gait differs.

| run | verdict | distance | walk vx | min z | max roll / pitch | max yaw error | MPC rate |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2026-10-31 baseline (walk ladder) | success | 2.61 m | 0.280 m/s | 0.934 m | 0.156 / 0.099 | 0.088 | 94.1 Hz |
| HEAD, 3 runs (trot ladder) | success 3/3 | 2.60-2.76 m | 0.256-0.307 m/s | 0.956-0.997 m | 0.060-0.160 / 0.023-0.067 | 0.109-0.160 | 93.7 Hz |

Same performance: the walk entry is smoother than the baseline's (no 1 m/s forward spike or 6 cm height dip), and the worst mid-walk roll (run 3, 0.16 rad on the tiles) matches the baseline's peak.
Rendered frames at each run's worst moment show normal trotting with flat footholds and no leg crossing.

[Ledge drop](results/upkie_ledge_drop.md): Upkie drives off a 5 cm and a 10 cm edge at 0.3 m/s, wheel KF driving and GT driving, all 4 pass.
The KF hides the drop from the MPC (error -16/+7 mm, within 5 mm in 0.17 s, the same decay as when it is only logged); GT driving crouches by the platform height and reaches down at the edge.
Run with `tests/tuning/upkie_ledge_drop.sh`, plot with `tests/tuning/plot_upkie_ledge_drop.py`.


## Faster Commands and the Joystick Demo (2026-11-15, Claude)

### Command rate limits

At the user's request `velocityCommandRateLimits` went from `[0.5, 0.5, 0.1, 2.0]` to `[10, 10, 2, 40]` (20x: [ax, ay] m/s^2, height rate m/s, yaw acceleration rad/s^2), so GUI and joystick moves take effect within a few solves.
The first run with the 2 m/s height limit fell right after the stand-up handover: the handover restarts the height reference at the measured 0.09 m, and at 2 m/s its rise to 0.30 m is a near step (the same mechanism as the clamp-on-reference failure below).
`ocs2.reference.takeoverHeightRate` (Upkie 0.1 m/s, default 0 = off for G1/H2) now sets the rate of that rise only; the command limit applies once the reference reaches the command.
With it the stand-up and 0.3 m/s roll are unchanged: +2.06 of 2.10 m, 0.29 m reached 2.08 s after takeover, max pitch/roll after the catch 0.007/0.000 rad.

### Locomotion demo on a terrain course (pure wheel_drive)

- `--terrain upkie_course` (`config/terrains/upkie/course_params.yaml`, `generate_upkie_course.py`) along world +x from the spawn: an uneven field at 0.5..1.5 m; a ramp up to 40 mm at 1.6..2.4 m, a plateau with a 10 mm step up at 2.9 m and down at 3.5 m, and a ramp down at 4.0..4.8 m, all 6 m wide (both wheels); then a narrow 40 mm ramp up and down at 5.4..7.0 m, y = 0.04..0.34 m, under the +y wheel only (wheels at y = +-0.19 m), the other wheel on the floor.
  Flat floor behind the spawn and beyond 7.0 m.
- `tests/upkie_demo.py standup|course|scan` runs the demos with the wheel KF in closed loop from the kneeling stand-up (`--source ground_truth_state` for GT).
  `course`, pure `wheel_drive` (the user dropped jump, walk and trot from this test; their designs need more work): a height test standing still (0.33, 0.22, 0.30 m, 2 s each), a straight pass at 0.3 m/s over the field, the full-width ramp/plateau/step/ramp down and the one-wheel ramp, then 24 s of seeded random joystick play on the floor beyond (1.2-2.5 s segments of pure translation, pure rotation, coupled motion or none).
  Default seed 6: both turn directions, a reverse segment, 4 pure rotations, 3 pure translations, 4 coupled; `scan` lists others.
- The stand-up catch leaves the heading 0.18-0.21 rad off and varies by about 0.03 rad between runs, too much for an open-loop pass to hit a 0.3 m wide ramp 6 m away.
  The harness therefore steers the pass like an operator: `--command-sequence` entries with a fifth element 1 take their yaw rate from the robot's own estimated heading and lateral offset from the spawn line (`wb_id_walk_test.line_hold_yaw_rate`; GT only when GT drives the controller).
- `tests/tuning/render_upkie_video.py PREFIX` renders a run to MP4 with the captions the demo writes (`PREFIX_labels.json`; the ramp-pass captions come from where the robot actually was).
  It replays the logged states offscreen (the simulation runs headless); free camera following the base from the side, azimuth 90 deg, so world +x (Upkie's front at spawn) is on the right; MuJoCo's default 45 deg vertical field of view.
  The "<-- FRONT" marker of the earlier stand-up videos pointed the wrong way and was removed.

### Results (wheel KF in control, from the kneeling stand-up)

| run | verdict | notes |
| --- | --- | --- |
| `standup` | pass | catch: hips split up to 1.42 rad, right wheel off 0.18 s, both off 90 ms, rolls 24 cm back at up to 0.78 m/s; standing at 0.30 m 2.15 s after takeover |
| `course`, seeds 6 and 2 | pass, pass | height test 0.330 / 0.220 / 0.300 m measured; pass at 0.29 m/s within 0.05-0.08 m of the line; field, ramps, plateau, 10 mm step and one-wheel ramp with max roll 0.004 rad and pitch 0.015 rad; on the one-wheel ramp the +y wheel rose 40 mm while the base stayed level (roll 0.002 rad); play max roll/pitch 0.002/0.006 rad |
| `course`, seed 9 (back field still in place) | pass | |
| `course`, seed 6 (back uneven field 0.5 m behind the spawn) | fall | 2.1 s after takeover: the stand-up catch rolled back 1.1 m (usually 0.25-0.35 m) onto that field; the field was removed |

### Found on the way

- **Full-width 20 mm step head-on** (both wheels hit the edge together), holding the line: 0.15 m/s stalls at the edge, 0.2 and 0.3 m/s fall, also with GT, so not the estimator; 10 mm passes at 0.3 m/s.
  At 0.3 m/s the wheels stop at the edge (0.29 -> 0.12 m/s), then the robot surges to 0.58 m/s, pops up and collapses from 0.34 to 0.08 m.
  Oblique crossings of the 20 mm step passed (one wheel at a time), as does the 20 mm one-wheel strip; the course step is 10 mm until this is solved.
- **Jump gait** (out of this test for now): it drifts forward 0.3-0.5 m/s with a zero speed command; jumping while driving moves 1.3-3x the commanded speed; one fall on flat floor 0.5 s after switching from `jump` back to `wheel_drive` (surge to 1.57 m/s, base collapsed); 2 of 3 earlier course seeds fell when a landing straddled a terrain edge; above about 0.31 m the legs lack stroke (0.323 m: in place one 0.70 rad pitch bounce, with turning a fall).
  Jumps at 0.30 m on flat ground, driving + turning or spinning in place, pass.
- **Yaw tracking while driving** is about 50% of the command (driving speed about 100%).
- **Stand-up catch roll-back** varies run to run (0.25-1.1 m); keep the area behind a kneeling start flat.

## Forward Control Frame (2026-11-15, Claude, after 08:05)

The user reported front and back reversed: the knees point to Upkie's back, but the base frame's +x, and so the GUI's forward vx, pointed toward the knees.
Checked in the model: at the 0.30 m posture the knee joints sit at base x = +0.096 m, ahead of the hips at x = 0, and a positive vx command drove along base +x.
So the robot's true front is base -x, and the joints named `left_*` are on the robot's right when it faces its front.

### What was done, and why this way

Commands are now given in a control frame `base_forward`, the base turned by pi about z, whose +x points away from the knees (`target.commandFrame: base_forward`, `target.commandFrameYaw: pi`).
The rotation is applied once, where commands enter the controller ([`ros2_procedural_mpc_motion_manager.cpp`](../src/common/ros2_procedural_mpc_motion_manager.cpp)): twist (vx, vy) is rotated into the base frame, the yaw rate and height are unchanged, and a base-pose command gives the control frame's orientation.
The launch publishes `base_forward` as a static TF child of `base`, so RViz shows the true front.
The robot spawns turned by pi (`upkie.xml` base `quat="0 0 0 1"`), so its front faces world +x and the test terrain; the URDF generator ignores the root body's pose, so `upkie.urdf` is byte-identical.
The harness and `evaluate_upkie_run.py` measure forward along the control frame.

Planning and estimation stay in the URDF base frame, and need no change: a fixed turn about the vertical leaves the height and the zero pitch/roll references, the joint-space posture table and stand-up plan, the frame-free wheel equalities, the IMU mounting (relative to the base) and the base-frame KF as they are.
Re-rooting the model at the forward frame would regenerate the URDF and every CppAD library, re-derive the IMU mounting and re-export the stand-up plan for identical behaviour, and the `left_*` names would still be mirrored.
`commandFrameYaw` defaults to 0, so G1/H2 are unchanged (H2 drive smoke run passes).

Convention for reading older sections of this file: they call base +x "forward", which is the true back.
For example "pitched back 0.71 rad" at the stand-up handover means the trunk leaned 0.71 rad toward the true front, and the catch's "overshoots forward at 1-2 m/s" is rolling backward.
In true terms the stand-up is: kneel with the knees behind the wheels and the trunk leaning back, push so the trunk pivots forward over the axles while the robot rolls about 6 cm backward, catch while rolling backward, then rise while rolling forward.

### Results (same tests, after the change)

Every run below moves along the control frame's +x: positive forward displacement means travel away from the knees; in the 0.3 m/s roll the knee joints trail the base by 0.096-0.101 m along the direction of travel.

| run (estimator closed loop from the kneeling stand-up unless GT) | verdict | forward / yaw | max pitch / roll after the catch | other |
| --- | --- | --- | --- | --- |
| roll 0.3 m/s and brake | pass | +2.06 of 2.10 m | 0.007 / 0.000 | estimate vs GT: height RMS 0.1 mm, vx RMS 0.002 m/s |
| yaw 1.0 rad/s at 0.22 m | pass | 7.17 of 9.0 rad | 0.002 / 0.001 | height 0.220 m |
| pitch push sequence | pass | - | 0.085 / 0.001 | |
| 20 mm strip | pass | +2.32 of 2.40 m | 0.006 / 0.000 | |
| ramp | pass | +2.21 of 2.40 m | 0.005 / 0.002 | estimated height is above the wheels' plane, so it differs from world z on the slope (RMS 18 mm) |
| uneven field 0.3 m/s | pass | +3.11 of 3.30 m | 0.007 / 0.005 | same (RMS 13 mm) |
| `jump` x4 in place / x1 rolling | pass | rolling +1.46 of 1.40 m | 0.044 / 0.009 | 0.16-0.21 s flight |
| `walk` at rest / rolling | pass | rolling +1.42 of 1.40 m | 0.016 / 0.021 | 5 lifts each, 0.13-0.15 s |
| `trot` at rest / rolling | pass | rolling +1.65 of 1.40 m | 0.023 / 0.065 (at rest) | 13 and 15 lifts, 0.11-0.18 s |
| GT: 0.38 m and 0.18 m requests | heights clamped to 0.330 / 0.220 m (verdict scores the request) | +2.66 of 2.70 m; 7.18 of 9.0 rad | 0.007 / 0.001 | |
| GT: 20 mm strip, pushes | pass | +2.26 of 2.40 m | 0.013 / 0.006; push 0.080 | |
| H2 drive (shared code changed) | pass | | | |

`trot` at rest reached 0.065 rad roll here against 0.032 rad before; one run each, so not separable from run-to-run variation yet.
The stand-up videos were re-rendered with true front/back subtitles and a "FRONT" marker for the user (not in the repository).
Committed as ab68ac8, e3e0a40 and e05ffbd.


## Estimated State, Stand-up, Hop and Single Support (2026-11-15, Claude)

Milestones 5-8 of "Next steps" now pass in simulation (MPC 200 Hz, flat unless stated).
The MPC runs without ground truth: a wheel-aware linear KF drives it from the kneeling idle through the planned stand-up, rolling, terrain, pushes, jumps and alternating wheel lifts.
Caveat for all estimator results: the simulated IMU and encoders are noise-free, so these are best-case numbers.

### Wheel-aware linear KF

[`LinearKfFloatingBaseEstimator`](https://github.com/wei-hsuan-cheng/legged_robot_state_estimator/blob/main/src/linear_kf_floating_base_estimator.cpp) gained `contactModel: rolling_wheel`.
A tire's contact point moves with the robot, so it is no landmark; what stays at rest without slip is the tread material at the contact.
Each wheel therefore measures the base velocity (minus the velocity of that material point relative to the base, wheel spin included) and the base height (the lowest point of the tire circle on the plane z = 0), and the state is base position and velocity only.
This is the proprioceptive model the MPC already uses: height above the wheels' contact plane, flat ground at zero.
`imuExtrinsics: true` removes Upkie's rotated, offset IMU mounting (URDF frame `imu`) from attitude, rate and acceleration; the MPC's bring-up tilt check does the same through `floatingBase.imuFrame`.
G1/H2 keep `contactModel: point` and `imuExtrinsics: false`, so their filters are unchanged.
Equations, code lines, gains and the comparison with the papers: [wheeled-biped state estimation](wheeled_biped_state_estimation.md).

Logged against GT while GT drives the MPC:

| run | height error | roll/pitch error | forward velocity error | drift |
| --- | --- | --- | --- | --- |
| roll 0.3 m/s and brake | RMS 0.2 mm | < 0.0001 rad | RMS 1 mm/s, max 8 mm/s | x 3 mm over 2.1 m, yaw 0 |
| yaw 1.0 rad/s | RMS 0.2 mm | < 0.0001 rad | RMS 2 mm/s | yaw 0 |
| jumps (estimator driving) | RMS 1-2 mm, max 12 mm | < 0.003 rad | RMS 0.05-0.10 m/s, up to 0.7 m/s at touchdown | - |

The touchdown spikes are tires landing while spinning (slip) plus the estimate odometry's 100 Hz sampling; they did not destabilise any run.

### Stand-up and handover

The planned stand-up (Codex's offline plan, played back open loop) passes on GT and on the estimator: idle on the knee housings for 3 s (the estimator initialises there), fold and push for 0.7 s, then the MPC catches the robot at 0.09 m and pitch -0.7 rad and ramps the height to 0.30 m.
Two fixes were needed:

1. The height clamp of the previous checkpoint acted on the MPC reference, so the catch's height ramp (restarted at the measured 0.09 m) became a 12 cm step and the robot ran away at 1.3-2 m/s and fell; the clamp now acts on the commanded height, before the rate limit.
2. The posture table now starts at 0.10 m, so the posture reference during that ramp is the balanced posture of the current height instead of the 0.20 m one.

The catch crosses the legs (wheel gap 36-42 cm for about 0.7 s, then symmetric again) and leaves the robot turned by 0.2 rad, to either side on different runs.
That split is how the MPC catches the robot, not a side effect.
Straightening the body from -0.71 rad within about 0.15 s saturates both wheel torques (1.7 N m) at once and the base overshoots forward at 1-2 m/s; rolling alone cannot move the support under the body fast enough, so the MPC swings one leg forward and one back with the 16 N m hips, like a catching step.
A cost on the tires' fore/aft offset in the base frame (weights 300, 1000 and 3000, tested and removed) kept the split under 3 mm and made all three catches fall 0.6 s after the handover, while the unrestricted catch survived every run (about 20, including the estimator acceptance set).
The fix belongs in the handover: a gentler catch, for example a pitch reference ramped from the measured pitch as the height already is, so the wheels are not saturated.

### Estimator acceptance (no GT in control, each from the kneeling stand-up)

| case | result | max pitch / roll from 3 s after the catch |
| --- | --- | --- |
| roll 0.3 m/s and brake | pass | 0.006 / 0.001 |
| yaw 1.0 rad/s at 0.22 m | pass, 7.16 of 9.0 rad (80%, as on GT) | 0.002 / 0.001 |
| pitch push sequence | balanced; the verdict reads NO_TRACKING only because the 0.01 m/s probe drive covered 7 of 20 mm | 0.089 / 0.001 (GT 0.081) |
| 20 mm strip | pass | 0.020 / 0.005 |
| 2-degree ramp | pass | 0.005 / 0.004 |
| uneven field 0.3 m/s | pass | 0.010 / 0.005 |

### Gait names

Upkie's gaits are `wheel_drive`, `jump`, `walk` and `trot` (the user's names).
`wheel_drive` (both wheels down, rolling and turning) is the rest gait: the first rung of `ocs2.gait.transitions.ladder`.
The motion manager used to require that rung to be called `stance`; it now takes the first rung, whatever its name, so G1/H2 (still `stance`) are unchanged (H2 drive smoke run passes).
The others are requested on `/humanoid/gait_command` (held while requested, `""` returns to `wheel_drive`).
The jump/walk tables further down were recorded under the earlier names `hop` (now `jump`), `alternate` (now `walk`) and `lift_left`/`lift_right` (single lifts, now a short `walk` request).

### All gaits in closed loop on the estimator (final check under the new names)

No GT in control; each run starts from the kneeling idle and planned stand-up; GT is only logged for the benchmark columns.

| gait | runs | verdict | wheel(s) off the ground | clearance | max pitch / roll | estimate vs GT during the gait |
| --- | --- | --- | --- | --- | --- | --- |
| `jump` | 4 in place | pass | 0.16-0.18 s | 10-11 mm | 0.037 / 0.014 | height RMS 1.5 mm, vx RMS 0.10 m/s (touchdown spikes to 0.64) |
| `jump` | 1 while rolling 0.2 m/s | pass, 1.28 of 1.40 m | 0.15 s | 10 mm | 0.029 / 0.008 | height RMS 0.9 mm, vx RMS 0.013 m/s |
| `walk` | at rest, 5 lifts | pass | 0.13-0.15 s | 6.5 mm | 0.016 / 0.020 | height RMS 0.7 mm, vx RMS 0.010 m/s |
| `walk` | rolling 0.2 m/s, 5 lifts | pass, 1.30 of 1.40 m | 0.13-0.15 s | 6.5-6.8 mm | 0.016 / 0.021 | height RMS 0.7 mm, vx RMS 0.011 m/s |
| `trot` | at rest, 13 lifts | pass | 0.12-0.15 s | 6.5-6.9 mm | 0.015 / 0.032 | height RMS 1.1 mm, vx RMS 0.022 m/s |
| `trot` | rolling 0.2 m/s, 15 lifts | pass, 1.09 of 1.40 m | 0.12-0.16 s | 6.5-6.9 mm | 0.015 / 0.031 | height RMS 1.1 mm, vx RMS 0.026 m/s |

Roll/pitch estimate errors stay below 0.0015 rad RMS in every gait.
`trot` while rolling covers 78% of the commanded distance (the lifts cost forward speed); `walk` and `jump` 91-93%.
On GT the same gaits measure alike (`trot` 13 and 17 lifts, 0.014 / 0.031), and the H2 drive smoke run passes after the rest-gait change.

### The stand-up handover in detail

The cut-over is the plan's own `handover_time`, 0.697 s after the playback starts (knee lift-off in the planning rollout, where the body's divergent component is about zero); it is time-based, not detected, and needs a valid MPC policy (the MPC solves from the start of the playback), else the bring-up faults.
Then a 0.05 s blend from the plan's last sample into the MPC; in the estimator run the playback starts at 4.01 s, the blend at 4.70 s and the MPC alone at 4.75 s.
During the catch the MPC's schedule stays `wheel_drive`, yet the contact sensors show the right wheel off the ground for 0.18 s (4.85-5.03 s, up to 8 mm) while the legs split to 36 cm, then landing and rejoining by about 5.45 s.
So the catching step is emergent, chosen by the MPC under saturated wheel torque but not planned as a step; scheduling a single-wheel phase at the handover would let the MPC plan it and its landing (not done).
Videos of this run (real time and 0.25x) were rendered from the replay for the user and are not in the repository.

### Jump (milestone 7)

Template `jump` (`[STANCE, FLY]`, 0.4 s stance, 0.15 s flight, 30 mm swing height).
A request reaches the plan about 0.3 s ahead plus the template's stance, so hold it at least 0.9 s for one jump.

| run | flight measured (both contact sensors < 0.5 N) | tire clearance | base rise | landing peak | max pitch / roll |
| --- | --- | --- | --- | --- | --- |
| one jump, GT | 0.15 s | 11 mm | 34 mm | 136 N per wheel | 0.037 / 0.003 |
| five jumps, GT | 0.15 s each | 10-11 mm | 35-40 mm | 108-170 N | 0.049 / 0.009 |
| jump while rolling 0.2 m/s, GT | 0.16 s | 11 mm | 38 mm | 125-160 N | 0.036 / 0.002 |
| jump while rolling, estimator from stand-up | 0.16-0.17 s | 10-11 mm | 42 mm | 142 N | small |
| four jumps, estimator from stand-up | 0.15-0.21 s | 9-11 mm | 40-43 mm | 56-242 N | small |

Torque at the limits in under 1% of samples (wheels); weight is about 53 N, so landings peak at 2-4.5 body weights per wheel.

### Walk and trot: single and alternating support (milestone 8)

`walk` is `[STANCE, RF, STANCE, LF]` (0.15 s lifts, 0.45 s double support, 20 mm swing height); `trot` is `[RF, STANCE, LF, STANCE]` (0.15 s lifts, 0.05 s double support).
Upkie has no hip roll, so with one wheel up the body tips toward the lifted side; the lifts stay short for that reason.

| run | lifted wheel off the ground | clearance | max pitch / roll |
| --- | --- | --- | --- |
| lift left / lift right, GT | 0.14 s, the other wheel stays loaded | 7 mm | 0.014 / 0.022 |
| walk x 5, GT, at rest and at 0.2 m/s | 0.13-0.14 s each | 7 mm | 0.015 / 0.022 |
| walk x 5, estimator from stand-up, at rest and at 0.2 m/s | 0.13-0.18 s | 7-12 mm | 0.038 / 0.046 worst lift |
| trot x 13 at rest and x 17 at 0.2 m/s, GT | 0.14-0.17 s each | 7 mm | 0.014 / 0.031 |
| single 0.3 s lift, GT | 0.29 s (stance wheel briefly unloaded 0.06 s) | 15 mm | 0.045 / 0.073 |

The 0.3 s lift survives but roll grows as expected (CoM 0.15 m inside the stance wheel); longer single support would need a pre-lean with unequal leg lengths, which the MPC does not plan by itself at these weights.

### How to run

```bash
H=src/legged_robot_mpc_controller/tests/wb_id_walk_test.py
CFG=/root/ocs2_ros2_ws/install/legged_robot_mpc_controller/share/legged_robot_mpc_controller/config/upkie
# estimator driving the MPC, from the kneeling idle (the default spawn and stand-up): roll, jump while rolling, brake
python3 $H --robot-name upkie --mpc-rate 200 --record-joints --record-tracking --max-yaw-error 100 \
  --source state_estimator --estimator humanoid_linear_kf --minimum-height 0.05 --startup-timeout 900 \
  --axis vx --speed 0.2 --hold 6 --ramp 1 --settle 6 --rest 4 --gait-sequence '[[9,"jump"],[9.9,""]]' --prefix /tmp/upkie_jump_est
# GT driving, estimator logged alongside: add --source ground_truth_state --log-estimator --estimator humanoid_linear_kf
python3 src/legged_robot_mpc_controller/tests/tuning/compare_upkie_estimate.py /tmp/upkie_jump_est --plot
python3 src/legged_robot_mpc_controller/tests/tuning/analyze_upkie_flight.py /tmp/upkie_jump_est --plot
```

Interactive: the plain launch (`robot_name:=upkie mpc_freq:=200`) spawns kneeling, stands up and runs on the linear KF; request a gait with `ros2 topic pub --once /humanoid/gait_command std_msgs/String "{data: jump}"` and release it with `"{data: ''}"`.
A standing spawn cannot run on the estimator: the robot cannot stand unbalanced while the filter initialises, so start from the kneeling idle.

### Open after this checkpoint

1. Leg crossing during the stand-up catch (above): it is the MPC's catching step under saturated wheel torque; make the catch gentler (pitch reference ramp) rather than forbid the split.
2. Sensor noise and biases: the filter has only seen perfect simulated sensors; add IMU/encoder noise in the simulator before trusting the tuning.
3. Touchdown slip: keep a landing wheel's rows inflated for a short settle time if the touchdown velocity spikes matter.
4. Longer single support (pre-lean), jumps with higher clearance, and repeat counts (N = 1-5 per case).


## Leg-Crossing Fix (2026-11-15, Claude)

Pushed as 3943180, 30b2410 and b7de5eb.
Shipped in `config/upkie/ros2_controllers.yaml`: posture by height (0.20-0.33 m table), commanded heights 0.22-0.33 m (`minBaseHeight`/`maxBaseHeight`), hip/knee posture 3/0.1 (terminal 6/0.2), `tangentialVelocityGain` 5; base height/pitch/roll weights unchanged at 3000/500/2000.
Every user observation is fixed in simulation (GT base, MPC 200 Hz) and the full flat/terrain regression passes; tables below.
Changed: [`TargetTrajectoriesCalculatorBase`](../include/legged_robot_mpc_controller/mpc/common/command/TargetTrajectoriesCalculatorBase.h) (optional posture-by-height table and height clamp), [`WbIdMpcTargetTrajectoriesCalculator.cpp`](../src/mpc/wb_id/command/WbIdMpcTargetTrajectoriesCalculator.cpp) (uses it), the WB-ID parameter schema and controller (`ocs2.reference.postureHeights` / `postureJointStates`), the table generator [`config/upkie/compute_posture_table.py`](../config/upkie/compute_posture_table.py) and the table in the Upkie YAML.
Without a table nothing changes, so H2/G1 behave as before.

### What shapes the leg posture: H2 versus Upkie (the user's question)

H2's leg posture comes mainly from its constraints, as the user expected.
In stance, `footMotionEquality` is a hard 6-DoF equality on each foot (still, height and tilt corrected), so with the base height/pitch/roll tracked a 6-DoF leg has no free motion left.
In swing, the foot height follows the swing path (hard) and the landing x/y comes from `captureFootPlacement` through `taskSpaceFootCost`.
H2's posture weights (hip pitch 3, knee 0.1) are regularizers on top; the hip one is commented as stopping "a persistent front/back stance".
Upkie has no equivalent: a rolling wheel constrains gap, tread slip, lateral slip and moment, but its spin is free, so each leg keeps one free sagittal motion (wheel fore/aft under the hip) and there is no foothold cost.
Balance pins the common mode (wheels under the CoM); the differential mode (one wheel ahead, one behind) is held by the joint-posture cost alone.

### Mechanism, from the reproduction runs

| Case (shipped weights, mesh tire) | Wheel fore/aft gap max | Hip asymmetry max | Tracking |
| --- | --- | --- | --- |
| 0.30 m, yaw 1.0 rad/s | 32 mm | 0.08 rad | yaw 70% |
| 0.22 m, yaw 1.0 rad/s | 379 mm | 1.20 rad | yaw 0% |
| 0.22 m, vx 0.3 m/s | 354 mm | 1.19 rad | vx 93% |
| 0.38 m request, vx 0.3 m/s | 30 mm | 0.48 rad | vx 92%; height -41 mm, knee straight, knee jitter 7-8 mrad |
| Ramp, vx 0.2 m/s | 224 mm | 0.71 rad | vx 93% |

At 0.22 m the legs first fold symmetrically, then split within a second during settling, before any velocity command (side-view frames confirm it).
At a fixed height each leg only sweeps fore/aft, and balance pins only the two wheels' mean; splitting by +/-d costs f(s+d) + f(s-d), which beats the symmetric f(s) when the posture cost f curves downward along the sweep.
Its curvature contains (q - q_ref) q'' terms, which become large and negative when the reference is far from the posture the height requires: at 0.22 m the balanced symmetric posture is hip -1.09 / knee -1.68 rad against the fixed reference -0.60 / -0.97.
On the ramp the GT base holds 0.30 m of absolute height while the ground rises, so the legs fold to about 0.23 m above the slope and split at 14 s the same way.
Yaw then fails geometrically: wheels 350 mm apart fore/aft have parallel axles that never meet, so without lateral slip a differential drive has no centre of rotation.
The 0.38 m GUI maximum is out of reach: straight legs give about 0.34 m, and the height cost (51-61% of the cost) pins the knees at the singularity, which is the jitter.

### Fix and results

Each height's balanced symmetric posture (level trunk, tires on the floor, tire contact under the whole-robot CoM) is precomputed by `compute_posture_table.py`; at 0.30 m it reproduces `defaultJointState` to six decimals.
The joint reference is interpolated at the target height, and commanded heights are clamped to `minBaseHeight`/`maxBaseHeight` (0.22-0.33 m; 0.33 m keeps a 0.5 rad knee bend), which the table must cover.

### Height range in the YAML

`ocs2.reference.minBaseHeight` / `maxBaseHeight` bound the commanded height in the WB-ID schema and every robot YAML.
They are absolute heights above the ground the model assumes, and `defaultBaseHeight` must lie between them.
They set the GUI slider ends and its published-command clamp, the clamp of position-command heights, and the clamp of the walking command's height in the MPC.
That clamp acts on the command before its rate limit, so the stand-up handover, which restarts the height ramp at the measured 0.10 m, still ramps up from there; a first version clamped the MPC reference itself, which turned that ramp into a 12 cm step and made the robot fall at the catch.
The controller refuses to start if a posture table does not cover the range, and the launch refuses a `ref_base_height` outside it.
Upkie is 0.22-0.33 m, so the GUI no longer offers the unreachable 0.38 m.
H2 (0.62-1.42 m) and G1 (0.395-1.195 m) are their former `defaultBaseHeight +/- 0.4`, so their behaviour is unchanged.
Experiment 1 also set H2's posture ratio (hip 3 / knee 0.1, terminal 6 / 0.2), passed with `--set` and not yet in the YAML.

| Case | Shipped | Exp 1: hip 3 / knee 0.1 | Exp 2: + posture by height |
| --- | --- | --- | --- |
| 0.22 m, yaw 1.0 | 379 mm, yaw 0% | 204 mm, yaw 10% | 11 mm, yaw 81% |
| 0.22 m, vx 0.3 | 354 mm, vx 93% | 168 mm, vx 102% | 1 mm, vx 98% |
| 0.30 m, yaw 1.0 | 32 mm, yaw 70% | 17 mm, yaw 74% | 15 mm, yaw 74% |
| 0.38 m request, vx 0.3 | knee jitter 7-8 mrad | 7-8 mrad | clamped to 0.33 m: 0.4 mrad, vx 99% |
| Ramp | 224 mm | 2 mm | 1 mm, vx 96% |
| 20 mm strip | FALL (mesh tire) | not run | SUCCESS; 241 mm sweep while the wheel stalls at the edge |

Tilt stays at or below 0.003 rad on flat ground in experiment 2.
The high-height runs report HEIGHT_TRACKING_ERROR only because the harness scores against the requested 0.38 m.
On the 20 mm strip the remaining sweep is the slip-feedback mechanism of the tire-collision section again (planned left traction follows tread slip, correlation 0.95, up to 46 N, wheel torque at 1.66 N m).

### Weight balance (cause 3)

With 1/(acceptable error)^2, normalised to H2's base height 150 (2 cm, 0.02 rad tilt, 0.05 m/s, 0.1 rad/s yaw rate, 0.2 rad/s tilt rates, 0.2 rad posture, 2 rad/s joint speed), velocity, posture and joint-velocity weights are already balanced; only the base pose is 3-20x high (height 3000 vs 150, pitch 500 vs 150, roll 2000 vs 150).
The 30 input weights are regularizers (x 0.001), as in H2.

Both reductions were tested on top of experiment 2 and rejected on the no-fall priority:

| Experiment | Flat, ramp, roll and brake | Push max pitch | 20 mm strip |
| --- | --- | --- | --- |
| 2: height/pitch/roll 3000/500/2000 | pass | 0.080 (shipped) | pass, max roll 0.028 |
| 3: 150/150/150 | pass; ramp lets the body rise 15 mm | 0.114 | FALL, roll 0.44 |
| 3b: height 150 only | pass; ramp lets the body rise 15 mm | 0.080 | FALL, roll 0.31 |

The stiff height and tilt weights are what hold the body when one wheel stalls at a step; the crossing was the fixed posture reference, not the height weight.

### Slip feedback on a blocked wheel (experiment 4)

On the 20 mm strip, 2 runs per gain on top of experiment 2:

| `tangentialVelocityGain` | Stall at the edge | Max planned left traction | Max roll | Leg sweep (wheel gap / hip asymmetry) |
| --- | --- | --- | --- | --- |
| 50 | 1.7 s | 44-46 N | 0.028-0.043 | 241-278 mm / 0.71-0.83 rad |
| 10 | 1.1-1.65 s | 22-38 N | 0.007-0.065 | 183-334 mm / 0.55-0.98 rad |
| 5 | 1.2 s | 16-17 N | 0.007-0.008 | 191-203 mm / 0.57 rad |

Gain 5 was consistent and chosen; the leg still sweeps about 20 cm while the wheel waits at the edge, because the body keeps tracking the commanded speed.

### Final regression (experiment 2 + gain 5)

| Case | Result |
| --- | --- |
| Push (4 pulses) | pass, max pitch 0.079-0.083 rad (shipped 0.080) |
| Roll 0.2 m/s and brake | pass, vx 97%, max pitch 0.006 rad |
| Yaw 1.5 rad/s | pass, 83% (shipped 75%) |
| Height steps 0.26 / 0.34 (clamped 0.33) / 0.30 m | pass, steady knee jitter 0.01 mrad |
| 0.22 m yaw 1.0 / vx 0.3 | pass: yaw 80%, vx 98%; wheel gap 14 / 1 mm |
| 0.38 m request, vx 0.3 | clamped to 0.33 m: vx 99%, knee bend 0.50 rad, no jitter (reported HEIGHT_TRACKING_ERROR against 0.38 m) |
| Ramp 0.2 m/s | pass x 2, vx 96%, wheel gap 1 mm |
| 10 mm strip with height steps | pass; wheel gap 24-44 mm steady (length compensation; shipped -24 to +6) |
| Rough field 0.3 m/s | pass, vx 98% |
| Rough field 0.15 m/s (old stall) | pass: past the old 0.64-0.67 m stall, 1.53 m at 0.12 m/s |
| 20 mm strip | pass x 4 (final YAML x 2), max roll 0.010-0.018 |
| 20 mm, 1 m wide strip | pass, max roll 0.006 |
| 20 mm strip, driving off its far end (forward one-wheel drop) | pass, roll 0.006 rad after the drop |
| 20 mm strip rotated 0.1 rad (meant as a side drop) | pass, but no drop happened: the robot aligned with the strip and rode its edge |

Runs are `/tmp/claude_{rep,e1,e2,e3,e3b,cand,fin}_*` and `/tmp/claude_e4k*` in `ros_jazzy`.
Evaluate any run with `tests/tuning/evaluate_upkie_run.py PREFIX --plot` (statistics, per-dimension cost shares, cmd/plan/GT plot sheet) and render frames with `tests/tuning/render_upkie_replay.py SCENE PREFIX_replay.json OUT.png t...`.

### Other findings

At 0.30 m the 1.0 rad/s yaw reaches 70-74%: the wheel speeds imply 0.72 rad/s and the body turns 0.70, so there is no slip; the MPC plans only about 0.71 because about 0.15 N m per wheel of unmodelled drag remains.
A flat tire on a plane is loaded at both rims, 44 mm apart, and scrubs when turning: mu N 0.022 m per tire is about 0.9 N m of yaw drag, matching; the MPC models a thin disk and re-plans from the measured yaw rate.
Codex's slow-yaw undertracking has the same cause; not yet addressed.


## Tire Collision Fix and 20 mm Edge Analysis (2026-11-14, Claude, after 22:00)

Stopped at the user's request before the weekly usage limit; nothing is committed.
Changed files: [`upkie.xml`](../description/mujoco/robots/upkie/upkie.xml) (tire collision shape), [`generate_upkie_urdf.py`](../description/urdf/robots/upkie/generate_upkie_urdf.py), [`MODEL_SOURCE.md`](../description/urdf/robots/upkie/MODEL_SOURCE.md), the terrain [README](../config/terrains/upkie/README.md) and this file.
No C++ or controller parameter changed; `upkie.urdf` regenerates byte-identical and `tests/test_upkie_urdf.py` passes.

### Why the 20 mm one-sided entry fell (primitive-cylinder tire)

Reproduced first: `claude_s20_base` fell at 10.31 s against Codex's 10.22 s, same configuration.
From `codex_upkie_finalbalance_split20`:

1. The left tire stopped at the strip at 7.7 s and stayed at x = 0.558-0.575 m for 2 s (42 mm from the face is the touching distance for 20 mm).
2. Wheel torque never saturated while stalled (|tau| <= 1.0 N m until 9.6 s); the measured edge load was intermittent, 12 N mean, above 2 N in 42% of samples.
3. The left wheel spun up against the edge (17 to 56 rad/s), so the measured tread slip grew to 1-3 m/s.
4. The rolling row's slip feedback (`tangentialVelocityGain` 50) turned that slip into planned left traction: correlation 0.97 between measured slip and planned fx, which rose from 3 to 112 N, with planned fz up to 157 N against a 54 N robot weight.
5. Those planned wrenches drove the body forward past the stuck wheel: left hip -0.58 to +0.70 rad, left knee -0.97 to +0.05 rad (straight leg); then roll went from -0.02 to -0.30 rad in 0.9 s.

So the fall mechanism is the MPC treating a blocked, spinning wheel as a gripping one, not torque limits and not the z = 0 gap term (the tire rose only 1-4 mm).

### The simulator made the edge a wall

Replaying the stalled poses in MuJoCo 3.13.0 (the version `mujoco_ros2_control` links) showed the tire overlapping the step by about 15 mm, with the shin's wheel-motor housing (`left_tibia_collision2`) resting on the corner.
MuJoCo's primitive cylinder against a box gives two rim contacts with the step face's horizontal normal (1, 0, 0), never the edge contact a real tire makes; details and the analytic check are in [MODEL_SOURCE.md](../description/urdf/robots/upkie/MODEL_SOURCE.md#tire-collision-shape).
The tire collision is now a 64-sided convex prism of the same size, which reproduces the textbook push thresholds over 10 and 20 mm steps.
Every earlier terrain result (Codex's ramp, split10, rough, split20) was obtained with the primitive tire, which made 10 mm edges easier and 20 mm edges harder than they are.

### One parameter experiment (primitive tire, not adopted)

`claude_s20_kdt5` (`--set ocs2.constraints.wheelContact.tangentialVelocityGain=5.0`) did not fall in 23 s (max roll 0.033 rad) but stalled at the edge (final x 0.63 m, mean vx 0.064 m/s).
That confirms the slip feedback drives the fall; it was not run on the rest of the suite, so it is not adopted.

### Mesh-tire regression (shipped weights, GT base, MPC 200 Hz, Codex's exact arguments)

| Prefix under `/tmp/` | Result | Measured |
| --- | --- | --- |
| `claude_mesh_height` | SUCCESS, 23 s | max roll/pitch 0.0003/0.0035 rad |
| `claude_mesh_yaw` | SUCCESS, 17 s | 1.5 rad/s request, 1.127 rad/s measured; max roll/pitch 0.0016/0.0032 rad |
| `claude_mesh_push` | SUCCESS, 25 s | four original pulses; max pitch 0.080 rad |
| `claude_mesh_roll` | SUCCESS, 27 s | 0.2 m/s and brake, 0.195 m/s mean; max pitch 0.0053 rad |
| `claude_mesh_ramp` | SUCCESS, 23 s | 0.188 m/s mean; max roll/pitch 0.0016/0.0106 rad |
| `claude_mesh_split10` | SUCCESS, 25 s | 0.141 m/s mean with height steps; max roll/pitch 0.0025/0.0096 rad |
| `claude_mesh_rough` | SUCCESS, 22 s | seed-7 field at 0.3 m/s, 0.290 m/s mean, 3.19 m final x; max roll/pitch 0.0028/0.0057 rad |
| `claude_mesh_split20` | FALL at 16.37 s, after climbing | see below |

With the mesh tire the 20 mm entry is climbed: the left wheel stalled 1.9 s with the same slip build-up (planned fx up to 45 N), then rose onto the strip at 9.8 s and drove on it at 0.19 m/s.
The stall turned the heading by +0.2 rad, which relative-twist tracking deliberately does not restore, so the robot drove diagonally; at 14.2 s the left tire ran off the strip's outer side (tire y 0.37 m, strip edge 0.34 m), dropped 20 mm sideways, the yaw spun up, and it fell at 16.4 s.
This is a new failure mode, a one-wheel lateral drop, partly set up by the 0.28 m wide strip; the entry itself now passes once.

### Odometry/estimation sensitivity (user's question)

x, y and yaw are gauge states here, as for H2/G1:

- In `base_twist` the target is re-anchored at the current pose every solve and integrated from the body-frame command ([WbIdMpcTargetTrajectoriesCalculator.cpp](../src/mpc/wb_id/command/WbIdMpcTargetTrajectoriesCalculator.cpp)).
- `BaseMotionTrackingCost` in RelativeTwist mode drops world x/y/yaw errors and compares horizontal velocity in each frame's heading ([BaseMotionTrackingCost.cpp](../src/mpc/common/cost/BaseMotionTrackingCost.cpp)).
- The plain quadratic cost has a zero base block ([config builder](../src/controller/config_builder.cpp)).
- The rolling, lateral no-slip and friction-cone rows use velocities and the world-up normal only, so a yaw rotation or x/y shift leaves them unchanged.

Roll and pitch are regulated to absolute zero, which is fine because the IMU observes them.
Absolute height z is the sensitive one: the height target is world z above the plane z = 0, and each wheel's gap row has a position term `kp_n (n . p_c - 0)` with `kp_n` 50.
An estimator must therefore report z relative to the wheel contact plane (leg kinematics with the ground under the wheels at 0, as G1's `height.source: kinematic`), not integrated IMU z; a 1 cm z drift would read as both wheels 1 cm in the air.
Only the explicit `base_pose` target mode tracks absolute pose, by design.

### User's manual test notes (2026-11-15), the first tuning target

- Flat, base height raised toward the 0.38 m maximum: the knees jitter more as they approach full extension (singularity); just below that, vx and yaw-rate tracking stay good.
- Flat, base height lowered: the two legs cross (one wheel ahead, one behind) and the yaw rate essentially cannot track.
- Driving onto the 2 cm strip: the legs also cross; the robot should instead let the leg give (compliance) and rise rather than push hard.
- Driving up the ramp: fine at first, then the legs start to cross the higher it climbs.
- The user's reading: base height (and tilt) are weighted so strongly that the optimizer sacrifices a symmetric leg posture for them; with less sensitivity the legs should keep the same knee direction and drive smoothly.
- Expected: vx and yaw rate trackable at every commanded height, no crossing at low height, on the step or on the ramp.

Candidate causes (status after the 2026-11-15 tuning; see "Leg-Crossing Fix" above):

1. `defaultJointState` is the 0.30 m posture at every commanded height. Confirmed as the cause of crossing; fixed by the posture-by-height table.
2. The model stays proprioceptive with the ground at z = 0, like H2, by the user's decision: no ground-relative height or gap references. With the GT base the ramp still folds the legs (absolute height 0.30 m over rising ground), but the posture fix keeps them symmetric.
3. Base height/tilt weights 3000/500/2000 are 3-20x above a balanced weighting, but lowering them made the 20 mm step fall; kept.

### Next, in order (replaces item 1 of "Next steps" below)

1. A real one-wheel side drop: the rotated-strip test aligned with the strip instead; drive across a strip's side edge on purpose (for example a yaw command while one wheel is on a narrow strip).
2. Yaw scrub: the flat tire's two loaded rims cost about 0.9 N m of yaw drag the MPC does not model (yaw 75-83% of the command); decide whether the tire collision should be crowned (one contact line, as a rubber tire) or the MPC should model the scrub.
3. The remaining leg sweep while a wheel waits at a step edge (about 20 cm): the body keeps tracking the commanded speed; consider easing the speed target when a wheel is blocked.
4. Repeat counts are 1-4 per case; run N >= 5 on the step and push cases before calling it robust.
5. The rest of the original list below (push envelope, estimator, stand-up, hop, single support) is unchanged.

Reproduction: scenes come from `tests/mujoco_scene.py --terrain split_height --split-height 0.02` and the other terrain commands in the [terrain README](../config/terrains/upkie/README.md); each `/tmp/claude_mesh_*.json` holds its full arguments.


## Current Height/Terrain Checkpoint (2026-11-14)

Handover deadline: 22:00 Asia/Taipei on 2026-11-14; Claude takes over afterward.
These results predate the tire-collision fix above and used the primitive-cylinder tire.
The final selected configuration keeps the original hip/knee posture weights 1/2 and uses base height/pitch/roll 3000/500/2000 in Q and Qf.
This is the current YAML; all weak-posture candidates described below are rejected experiments, not the retained configuration.
`codex_upkie_finalbalance_yaw` passed the 1.5 rad/s abrupt turn at requested 200 Hz: measured mean 1.14565 rad/s, max pitch/roll 0.00388/0.00194 rad and 0.0656 m drift.
It retains a strong weighted preference for balance, not a mathematical hard priority or a guarantee against falls.

Final-configuration acceptance (all requested MPC 200 Hz, MRT 1 kHz, GT base state and no terrain map):

| Prefix under `/tmp/` | Result | Measured behavior |
| --- | --- | --- |
| `codex_upkie_finalbalance_height` | SUCCESS, 23 s | 0.26 / 0.34 / 0.30 m steps: settled mean errors 1.82 / 9.93 / 0.10 mm; max pitch/roll 0.00307/0.000283 rad |
| `codex_upkie_finalbalance_yaw` | SUCCESS, 17 s | Abrupt 1.5 rad/s request averaged 1.14565 rad/s; max pitch/roll 0.00388/0.00194 rad |
| `codex_upkie_finalbalance_ramp` | SUCCESS, 23 s | 2-degree ramp, 0.2 m/s request averaged 0.19321 m/s; max pitch/roll 0.01044/0.00179 rad |
| `codex_upkie_finalbalance_split10` | SUCCESS, 25 s | 10 mm unequal supports plus 0.34/0.30 m height commands; height errors 8.06/0.83 mm; max pitch/roll 0.00757/0.00261 rad |
| `codex_upkie_finalbalance_rough` | SUCCESS, 22 s | Seed-7 field, 0.3 m/s request averaged 0.29260 m/s; displacement 3.202 m; max pitch/roll 0.01068/0.00645 rad |
| `codex_upkie_finalbalance_push` | SUCCESS, 25 s | All four original pulses verified; max pitch/roll 0.07860/0.000440 rad; final recovery pitch <=0.00410 rad |
| `codex_upkie_finalbalance_split20` | FALL at 10.22 s | Final weights still do not handle the 20 mm one-sided vertical entry at a 0.2 m/s command; leave this as an explicit open issue |

The larger final height error is intentional relative to the rejected 3.55 mm-error candidate: balance, a stable leg-fold preference and turning are more important than exact height.
The old static 0.34 m request had 33.11 mm bias; the selected configuration reduces it to 9.93 mm without weakening the original posture cost.
All measured joints stayed below their effort limits in the final height, yaw, ramp and split10 tests.
Final mean logged rates were 190.25 Hz (height), 191.36 Hz (yaw), 192.41 Hz (ramp), 191.06 Hz (split10), and 191.42 Hz (rough).
Mean advance times for those runs were 1.67-1.94 ms, with p95 2.12-3.10 ms, but individual outliers reached 50.62 ms; there is no hard real-time or exact-200-Hz guarantee.
The Release install/build completed successfully in 4.63 s with no C++ changes or code-generation regeneration; 17 focused GUI, stand-up-data, terrain-generator and scene-compilation tests passed.
The plot asset linked below has been regenerated from these final-configuration runs, not the earlier weak-posture trials.

Reproduce the height profile from the sourced container workspace:

```bash
python3 src/legged_robot_mpc_controller/tests/wb_id_walk_test.py \
  --robot-name upkie --source ground_truth_state --mpc-rate 200 \
  --axis vx --speed 0 --height-sequence '[[4,0.26],[10,0.34],[16,0.30]]' \
  --hold 23 --ramp 0 --settle 0 --rest 0 --minimum-height 0.15 \
  --record-joints --record-tracking --prefix /tmp/upkie_height_mine
```

For exact terrain commands, each container prefix has its complete `.json` arguments and evaluated `.yaml` parameter snapshot.
Generate the selected temporary scene first using the commands in `config/terrains/upkie/README.md`; no extra installed robot `scene_*.xml` files are needed.
All simulations are intentionally stopped for the 22:00 handover; do not launch overlapping tests on the shared ROS topics.
No further test or controller change is scheduled after this checkpoint.


### Earlier tuning trials

At 21:39 an intermediate maximum-yaw regression exposed severe undertracking with the provisional 0.05/0.1 posture weights below: 1.5 rad/s requested, only 0.07866 rad/s measured, despite remaining upright.
Increasing yaw-rate weight from 10 to 100 did not fix it (0.15439 rad/s, 0.688 m translation drift).
Logged and measured right-knee motion crossed the nominal bending branch (about +0.978 to -0.537 rad); restoring the full posture weights recovered turning.
Do not treat the provisional height-only tuning as a complete yaw-compatible checkpoint.
The user clarified at about 21:42 that pitch/roll stability and fall avoidance outrank height precision, matching leg lengths, yaw drift and XY drift.
Do not pursue exact height/velocity tracking at the cost of losing balance or add new objective/constraint structures merely to improve a tracking metric.
Restoring full posture weights 1/2 with height weight 10000 recovered the 1.5 rad/s turn (1.14294 rad/s measured, max pitch/roll 0.00683/0.00292 rad) in `codex_upkie_heighttune_posture1_yaw`, but this high-height-weight candidate is not selected without terrain validation.
Another rejected candidate used height/pitch/roll 3000/500/2000, hip position 0.05/0.1 (Q/Qf), and the original knee position 1/2.
Its `codex_upkie_balancefirst_split20` still fell at 10.73 s on the 20 mm one-sided entry, and `codex_upkie_balancefirst_yaw` undertracked at 0.30974 rad/s with another knee-branch reversal; stronger tilt weights with weak hips were not sufficient.
The user has independently tested smooth driving/turning at requested MPC 200 Hz; use `mpc_freq:=200` in Upkie examples and keep MRT at 1 kHz and physics/PD at 2 kHz.
The shared launch still defaults to 100 Hz for other robots; the Upkie documentation and its acceptance suite select 200 explicitly.
New measurements here target 200 Hz and average about 190-192 Hz on the VM, not a guaranteed exact 200 Hz.
The historical 100 Hz results and earlier conservative rate advice below are superseded for the current manual-testing recommendation, not rewritten as 200 Hz evidence.

The first, now-rejected tuning changed these existing Q/Qf entries in `config/upkie/ros2_controllers.yaml`:

| Weight | Before | Rejected Intermediate | Reason for the trial |
| --- | --- | --- | --- |
| Base height, Q and Qf | 100 | 1000 | Reduce height bias while retaining a soft objective |
| Base pitch/roll, Q and Qf | 20 / 50 | 100 / 500 | Prefer trunk balance while the legs change length independently |
| Hip/knee position, Q | 1 | 0.05 | Stop the nominal crouch fighting a new height or unequal supports |
| Hip/knee position, Qf | 2 | 0.1 | Avoid forcing the nominal crouch at the horizon end |

Wheel-angle weights remain zero; no new cost, constraint, planner, runtime C++ change, PD gain, torque limit or friction value was added for this tuning.
The existing wheel equality gains remain 50/50/50 for normal position/normal velocity/tangential velocity.
Trials with normal-position gain 5 or 0, normal-velocity gain 5, forward-velocity weight 100, and roll weight 2000 combined with weak posture did not resolve the tested larger-edge failures; those trial combinations are not retained.
No new CppAD library generation is required for these YAML weight changes.
The table and early terrain results below describe the intermediate candidate; use the final regression table added at handover for current-parameter claims.

Flat static comparison at a 0.34 m request: the old weights settled at 0.30689 m (33.11 mm low); increasing height weight alone to 3000 reached 0.33027 m but increased pitch lean to about 0.032 rad.
The rejected weak-posture height/tilt combination reached 0.33664 m with max pitch 0.00143 rad in that trial.
The tiny 0.001 m/s static-test command failed its velocity-tracking verdict with those weights, but the height/attitude statistics are the intended comparison; do not label it a velocity success.

Earlier intermediate-parameter tests used `base_twist`, simulator base-state feedback, no terrain-map input and no stair/terrain-walking planner:

| Container prefix under `/tmp/` | Result | Evidence |
| --- | --- | --- |
| `codex_upkie_height_steps` | SUCCESS, 23 s | Height steps 0.30 -> 0.26 -> 0.34 -> 0.30 m; steady mean errors 0.10 / 0.80 / 3.55 / 0.44 mm after excluding the first 2 s of each step; max pitch/roll 0.00344/0.000193 rad |
| `codex_upkie_ramp_gain50` | SUCCESS, 23 s | 2-degree ramp, 0.2 m/s request averaged 0.19480 m/s; displacement 2.257 m; max pitch/roll 0.02225/0.00105 rad |
| `codex_upkie_split10_gain50` | SUCCESS, 25 s | Left tire on a 10 mm strip, right on floor; 0.15 m/s request averaged 0.14874 m/s; measured wheel-center difference about 10.02 mm while base roll averaged 0.00013 rad over x=1-2 m |
| `codex_upkie_split10_height` | SUCCESS, 25 s | Same unequal supports while commanding 0.34 m at 12 s and 0.30 m at 19 s; mean height errors 2.15 mm / 0.71 mm after settling; max pitch/roll 0.01052/0.00301 rad |
| `codex_upkie_rough_v30` | SUCCESS, 22 s | Seed-7 low uneven field; 0.3 m/s request averaged 0.29320 m/s; displacement 3.206 m; max pitch/roll 0.02362/0.00850 rad |
| `codex_upkie_rough_v30_repeat` | SUCCESS, 22 s | Independent repeat, 0.28995 m/s; displacement 3.189 m; max pitch/roll 0.03531/0.00943 rad |
| `codex_upkie_heighttune_push200` | SUCCESS, 25 s | All four original pulses verified; max pitch 0.12774 rad; final recovery pitch <=0.00584 rad |

The new profile files and regeneration/manual test commands are in `config/terrains/upkie/README.md`.
The ramp starts at x=0.6 m, rises 2 degrees over 3 m, and has an untested far-edge drop; the passing test stopped before it.
The uneven field spans x=0.5-4.5 m, y=-1-1 m with 0.25 m tiles, seeded 0.67-21.92 mm tops and 3.83-6.85 mm edge-neighbor jumps.
Floor-to-first-tile jumps are exempt from that neighbor range.
Do not overwrite the shared humanoid terrain parameters to regenerate this small-wheel variant.

Important unresolved limits:

- `codex_upkie_rough_gain50`, `rough_gain5_vx100` and `rough_compliant` remained upright but stalled near x=0.64-0.67 m at 0.15 m/s, rather than traversing the field.
  The first stalled trial had one wheel spinning against the entry while the other had climbed; weak world-plane height feedback alone was not the cure.
- `codex_upkie_split20_height` fell at 8.92 s on the 20 mm one-sided vertical entry at a 0.3 m/s command, before the scheduled height change.
  `codex_upkie_split20_roll2000` also fell at 13.38 s with roll weight 2000 and normal-position gain 5 at 0.2 m/s.
  Therefore the fall is not evidence that a height-command step caused it, and neither simply raising roll weight nor loosening normal position was sufficient.
  These are failed stress tests, not accepted capabilities.
- Height remains an absolute world-z base-origin target, not ground-relative clearance; the controller's support plane still assumes world z=0 with an upright normal.
  Small terrain errors are absorbed in receding-horizon feedback and finite SQP residuals, not represented by an identified per-wheel terrain plane.
  Ground truth supplies only the robot base state, not the upcoming terrain; estimated-state rolling control remains unimplemented.

Visual evidence: `docs/design_notes/wheeled_biped/assets/upkie_height_terrain.png` contains height steps, unequal measured wheel support levels and base pitch/roll traces.
It is reproducible with `tests/tuning/plot_upkie_height_terrain.py`; measured-state replay screenshots were also inspected at `/tmp/codex_upkie_terrain_visual.png` on the Mac, including the larger-step failure.
The test harness now supports `--height-sequence '[[seconds,height_m],...]'`, writes `_height.csv`, and reports per-step settled errors; production control is unchanged.
Eleven focused geometry/generator/scene-compilation tests passed after adding the small-wheel fixtures.
The intermediate user commit `b8baeee` already contains the terrain fixtures/docs/harness; the final checkpoint adds the selected YAML weights, current results, plot/reproduction script and open-issue handoff.


## Branch Checkpoint (2026-11-14)

The user requested committing and pushing the complete current Upkie checkpoint with a detailed commit message, retaining the current code and parameter values.
The checkpoint includes model assets and provenance, rolling-contact and inverse-dynamics extensions, wheel-drive configuration, optional stand-up playback, diagnostics, acceptance-test tooling and formulation documentation.
Research and initial implementation notes live under `docs/design_notes/wheeled_biped/`, not beside the formal formulation document.
The low-level PD execution was verified by source inspection: hardware `write()` runs every physics step using live MuJoCo joint state, while MRT updates the held references, feedforward and gains.
For the default Upkie scene this means 2 kHz PD with 1 kHz MRT and a requested 100 Hz MPC rate.
No new build or simulator test was run for the documentation and commit/push steps; the results below remain the prior recorded evidence, not fresh validation of the complete checkpoint.
Outstanding work remains the friction/damping comparison, repeated acceptance suite, full-stack stand-up, hop/single-support development, rolling-contact estimation and G1/H2 regressions.


## Scene Style Alignment (2026-11-14)

Upkie's `scene.xml` now follows H2's short composition layout: timestep, background, optional terrain/object includes, then robot.
The new `common/backgrounds/background_night_upkie.xml` reuses the humanoid night appearance, textures, lighting strengths and floor properties, but aims lights at `base` and uses smaller viewer framing.
The existing G1/H2 backgrounds are unchanged, and Upkie's original robot colors and material definitions remain intact.
Ramp and uneven-field includes are present as comments, so the default Upkie scene remains flat and does not imply newly validated terrain locomotion.
`implicitfast` moved into `upkie.xml` beside its existing four no-slip iterations, while the scene retains the 0.0005 s timestep and therefore 2 kHz physics-rate PD.
No controller code, gains, actuator caps, inertias, contact geometry or friction parameters were changed.
Local MuJoCo 4.0.1 compilation compared 38 physical arrays/options against the prior scene, all exactly unchanged, including joint/body parameters, contact settings and actuator limits.
A static render at the configured standing pose was visually inspected; the temporary preview is `/tmp/codex_upkie_night.png` on the Mac.
Updated scene-layout tests cover Upkie's assets, night-style/light targets, common floor physics, and flat/ramp/rough fixtures.
Four focused scene tests passed; the complete layout suite passed 14 of 15 tests, with the remaining pre-existing xacro ramp test failing on last-digit vertex-string formatting in the local environment.
The same ramp failure was reproduced from HEAD without the test changes; no terrain files were regenerated to hide it.
These checks compile/render scenes, not closed-loop MPC validation or a ROS build; no robot-controller simulation was launched.


## URDF Visualization Fix and Rate Headroom (2026-11-14)

The user reported correct MJCF rendering but disconnected leg meshes in RViz.
The generator's quaternion-to-RPY conversion lost the coupled roll/yaw rotation at exactly +/-90-degree pitch, producing rotation-matrix entry errors as large as 1.0 for ten geometries.
Added an explicit singular branch, regenerated the URDF and corrected six visual meshes plus four collision primitives.
All seven joint definitions and seven inertial blocks remain byte-for-byte identical as parsed XML; no MJCF, controller gains, contact equalities or MPC settings changed.
Three local regression tests pass: exact/near-singular rotations, all source quaternions and generated geometry/joint/IMU pose agreement.
An offline MuJoCo import/render of the old and corrected URDF reproduced the user's visual defect and confirmed that the corrected model matches the MJCF assembly.
The temporary three-panel comparison is `/tmp/codex_upkie_urdf_comparison.png` on the Mac; it is a static asset check, not an RViz or closed-loop runtime test.
No ROS nodes, builds or closed-loop tests were started, and the user's separate `description/urdf/env.urdf.xacro` edit was left untouched.
Relaunch the robot-state publisher and visualization to reload the corrected URDF; the generator fix does not require new CppAD libraries because the rigid-body model is unchanged.

The user's runtime logs request 100 Hz and measure about 97.7-98.0 Hz, with average MPC advances around 1.8-2.0 ms and observed interval peaks up to 4.9 ms.
The worker deliberately sleeps until its target period, so these logs do not imply a 100 Hz computation ceiling.
The measured advance excludes some post-solve diagnostics/publication and does not bound future worst-case latency.
Recommend 150 Hz as the next trial (6.67 ms period), or 125 Hz (8 ms) for more scheduling margin; neither rate has been validated here.
Do not claim stable 200 Hz from this evidence: its 5 ms budget leaves only about 0.1 ms beyond the observed 4.9 ms solve peak, before other work and scheduling jitter.
Keep the current controller parameters unchanged until the user requests a rate change or benchmark.
The reported zero solver exceptions and zero torque-window overruns are useful health evidence, but the logged equality residuals are not a physical stability guarantee.
Per-term maximum SSE is an unweighted sum over intermediate nodes in the diagnostic loop, whereas the aggregate solver metric uses its own accumulation; do not interpret their different numerical scales as a logging contradiction or a per-joint torque error.


## Formulation Documentation (2026-11-14)

Expanded the formulation with a source-to-code traceability table, exact paper sections/equations/pages and links next to the relevant formulas.
The notes distinguish world-aligned tire-center wrenches from body-axis or world-origin wrenches, and identify the six-wrench layout and shared lateral row as local adaptations.
Friction references support a differentiable model family, not the current numeric values: 0.1 Nm friction and 0.005 kg m^2 armature come from the MJCF, while 0.05 rad/s is an unoptimized local smoothing choice.
Documented the different tanh scale/sign conventions in Pyrhonen et al. Eq. (10), the actual partial-test evidence, and a proposed future calibration protocol clearly separated from completed tests.
No new tuning, runtime validation or controller changes were performed for the reference update.
Added the implementation-specific math document linked above after reading the current controller, configuration builder, contact kinematics, cost evaluators and OCS2 penalty functions.
It uses the existing humanoid document's dollar-delimited inline/display LaTeX and one-sentence-per-line prose, with two blank lines before headings.
It distinguishes the 24-state/30-input Euler-coordinate OCP, full-horizon RNEA, armature and smoothed Coulomb friction, eleven double-support wheel-contact rows, tracking costs, soft inequalities and final actuator clipping.
The document records the shared friction cone's default regularization of 25 N^2, whose zero-tangential-force nonnegative-residual threshold is about 8.33 N at coefficient 0.6.
It also records that the shared lateral equality is a signed average without axle-sign alignment, so it is not a proof of individual-wheel lateral no-slip; cancellation and equality rank need checking in future tests.
No controller code, parameters, model assets, build or simulation were changed or run for this documentation update.


## Rolling-contact Estimator Scope (2026-11-14)

Documented the need for rolling-contact estimation and its primary reference in [formulation Section 7.5](wheeled_biped_whole_body_inverse_dynamics_mpc.md#75-rolling-contact-state-estimation).
[Hosseini, Rodriguez and Behnke, State Estimation for Hybrid Locomotion of Driving-Stepping Quadrupeds, IRC 2022](https://www.ais.uni-bonn.de/~hosseini/se-dsq/IEEE_IRC_22_StateEstimationForDrivingSteppingQuadrupeds.pdf), Fig. 1 and its wheel-aware state-estimation formulation, is a direct reference for adapting legged Kalman-filter measurements to wheel geometry and rolling motion.
Source inspection confirms that our current linear KF assumes stationary planted-contact landmarks; selecting it unchanged is not a validated wheel-drive estimator.
The required main output remains floating-base pose and velocity, but tire-center motion must be distinguished from the approximately zero material tread velocity under no slip.
First adapt velocity and ground-relative height measurements using IMU, leg/wheel encoders and configured tire geometry, with contact/slip reliability gating.
Slip, effective radius, terrain normal and additional biases are optional extensions rather than automatically required extra states; contact forces can remain outside the estimator state.
Proprioception does not supply drift-free global XY/yaw, and arbitrary terrain elevation is not independently observable without assumptions or additional sensing.
Current Upkie runtime evidence still uses ground truth; no rolling estimator implementation, build or estimated-state closed-loop validation was added in this checkpoint.
The next estimator milestone is an estimated-versus-simulator comparison followed by closed-loop balance, drive, braking and push acceptance on estimated state.


## Yaw/Push Failure Fix and Validation (2026-11-14)

The user reported that forward/backward driving works but yaw-only commands and pushes immediately destabilize Upkie.
A baseline 0.3 rad/s yaw test at 100 Hz reproduced a fall 5.84 s after takeover, about 1.84 s after the yaw ramp began; artifacts are `/tmp/codex_upkie_yaw_baseline*` in `ros_jazzy`.
The original four-pulse push sequence also fell at 7.01 s, during recovery from the second pitch-torque pulse, before either force pulse; artifacts are `/tmp/codex_upkie_push_baseline*`.
Before the yaw fall, hip/knee position tracking errors stayed below roughly 0.010/0.006 rad, without actuator saturation, while planned and measured base behavior diverged.
Two implementation defects were found rather than treating this as missing turning capability or immediately retuning costs.

1. The mean lateral row averaged opposite signed wheel axles, canceling at the symmetric posture: its acceleration Jacobian norm was 1.52e-14 versus 1.04 after expressing both wheels in a common lateral basis.
   The corrected row uses the first wheel's lateral direction for every supporting wheel and includes the rotating-direction derivative; longitudinal slip now includes that derivative as well.
   This still constrains mean lateral slip, not independently both tires, and single-support/large-asymmetric-axle cases remain unvalidated.
   Generated wheel libraries use `_v2` names so existing `_v1` tapes cannot silently retain the old function.
2. MuJoCo ground-truth feedback mixed link-frame pose with inertial-frame/COM twist: `mj_objectVelocity(..., mjOBJ_BODY, ..., 1)` returns the principal-inertia frame, not the regular body frame.
   Upkie's base inertia axes are nearly 90 degrees from its link axes; pure physical yaw of 0.3 rad/s returned approximately `[0.01125, 0.29972, -0.00625]` in that wrong basis, which the controller interpreted as link-frame angular velocity.
   Both ros2_control body-state feedback and published odometry now use `mjOBJ_XBODY`, consistent with `xpos/xquat` and the advertised child frame.
   See [MuJoCo 3.3.2 source, mj_objectVelocity](https://github.com/google-deepmind/mujoco/blob/3.3.2/src/engine/engine_support.c#L1166); this simulator fix is in the separate `mujoco_ros2_control` repository and requires rebuilding it too.
   A synthetic rotated/off-center-inertia regression test matches link-origin Jacobians for yaw, pitch, translation and mixed motion, and verifies both feedback paths select XBODY.

The GUI height slider and published-command clamp now use `defaultBaseHeight +/- maxDeltaPelvisHeight` from the selected YAML instead of hard-coded 0.2-1.0 m (superseded on 2026-11-15 by absolute `minBaseHeight`/`maxBaseHeight`).
Upkie therefore spans 0.22-0.38 m with 0.30 m at the slider center, while H2 can command its configured heights above 1 m.
The launch passes the existing height delta to the GUI without adding a launch argument or controller parameter; four headless GUI mapping/clamping tests pass, including a fixed-height zero-delta configuration.
Both packages were rebuilt in Release in `ros_jazzy`; wheel `_v2` CppAD functions were generated on first launch and reused afterward.
No MPC cost, constraint gain, PD gain, actuator cap, friction value or command slew limit was retuned.
The following current-parameter tests used ground-truth feedback, an isolated flat scene, requested MPC 100 Hz and MRT 1 kHz, with tracking and joint logging.

| Test/artifact prefix in container `/tmp/` | Result | Key observation |
| --- | --- | --- |
| `codex_upkie_yaw_fixed_1` | Balanced for 19 s; tracking verdict NO_TRACKING | +0.3 rad/s command averaged +0.145 rad/s; max pitch 0.00551 rad, roll 0.00260 rad; slow yaw still undertracks |
| `codex_upkie_yaw_fixed_reverse` | SUCCESS, 19 s | -0.6 rad/s command averaged -0.359 rad/s; max pitch 0.00374 rad, roll 0.00328 rad |
| `codex_upkie_yaw_fixed_max` | SUCCESS, 17 s | Abrupt +1.5 rad/s command with harness ramp 0, controller slew unchanged; mean +1.121 rad/s, max pitch 0.01036 rad, roll 0.00282 rad |
| `codex_upkie_push_fixed_1` | SUCCESS, all four pulses verified | 25 s; max pitch 0.1853 rad, roll 0.000633 rad; final recovery pitch <=0.0103 rad |
| `upkie_codex_fixed_push_1`, `upkie_codex_fixed_push_2` | SUCCESS, both full sequences verified | Two repeats of the suite's 26 s push/drive test; max pitch 0.1848/0.1846 rad, roll <=0.000220 rad |
| `upkie_codex_fixed_roll_1`, `upkie_codex_fixed_roll_2` | SUCCESS | Two 27 s forward/brake tests; measured mean +0.2017/+0.2017 m/s for +0.2 m/s |
| `codex_upkie_reverse_drive` | SUCCESS, 16 s | Measured mean -0.1996 m/s for -0.2 m/s; max pitch 0.01359 rad, roll 0.000228 rad |
| `codex_h2_xbody_regression` | SUCCESS, 15 s | Shared simulator-frame change: H2 forward/brake smoke test, no fall, max pitch 0.02597 rad and roll 0.01472 rad; this is not a full H2 regression |
| `codex_g1_xbody_regression` | SUCCESS, 15 s | G1 forward/brake smoke test, no fall, mean +0.1778 m/s for +0.2 m/s; max pitch 0.00841 rad and roll 0.00586 rad |

Push disturbances were unchanged: +/-1.5 Nm pitch torque then +/-6 N forward force, each 0.2 s, with 3 s pauses.
In the first corrected push trial both contact flags stayed true, measured normal loads remained positive during recovery, and no joint reached the configured effort limits.
The fixed yaw trial's pre-fall-window rate-versus-pose-derivative RMS mismatch dropped from 0.0436 to 0.00230 rad/s for yaw, and from 0.0778 to 0.000719 rad/s for pitch.
The phase/sampling comparison is diagnostic rather than an exact trajectory-matched estimator benchmark.
Joint command/measurement plots show tight position tracking after the fixes; wheel velocities use the mirrored encoder sign convention, so both encoder speeds having the same sign during an in-place turn is correct.
Typical mean solves were 1.9-2.6 ms and p95 about 4.0-4.4 ms; actual logged rate was mostly 96-98 Hz at the requested 100 Hz.
Occasional wall-time outliers occurred, including a 263 ms sample in the first push run, so the earlier 4.9 ms peak is not a worst-case bound and no higher-rate guarantee is justified.
Retain 100 Hz for this tested checkpoint rather than changing frequency while validating the model fixes.
Slow-turn tracking, yaw deadband/friction effects, arbitrary push directions and larger disturbances remain tuning/validation work; the current result is not a guarantee of general push recovery.

Visual evidence on the Mac: `/tmp/codex_upkie_yaw_replay.png` compares measured-state replays of the original 0.3 rad/s fall with the corrected 1.5 rad/s turn, and `/tmp/codex_upkie_push_fixed_1_wheeled.png` shows attitude, velocity, slip, contact force and effort recovery curves.
The mapped Tk GUI was also captured and inspected at `/tmp/codex_upkie_gui_height.png`, with a centered 0.300 m slider and labeled 0.220/0.380 m endpoints; its preview callback publishes nothing.
The analyzer now writes `_wheeled_tracking.png` with planned/measured yaw rate, per-joint command errors and pose-derivative consistency, and includes these statistics in the JSON summary.
The analytic wheel geometry/basis derivative executable passed finite-difference regression checks; four headless GUI tests and two sourced ROS launch-resolution tests passed, as did the two simulator feedback-frame tests.
No simulator-frame compatibility switch was added: XBODY restores the already-advertised link-frame contract rather than offering a second measurement convention.


## Follow-up Model Audit (2026-11-14)

The frame correction is shared with H2/G1: their ground-truth twist now follows the link axes and origin that their pose and controller already assume.
It changes numerical feedback when the inertia axes or COM differ, but does not change those robots' MPC equations, weights, gains or estimator implementation.
H2 also passed `/tmp/codex_h2_xbody_yaw_audit` at requested 80 Hz: +0.3 rad/s averaged +0.29645 rad/s, max pitch/roll 0.01582/0.02635 rad, with no fall over 18 s.
That in-place turn drifted 0.495 m, so it is a turning smoke test rather than proof of unchanged full H2 performance.

The audit compared the generated RNEA and wheel equations against direct Pinocchio calculations, differentiated the material tread slip numerically along the double-integrator trajectory, checked every state/input Jacobian column, checked wrench virtual work, and checked double-support input-equality rank at 12 nominal/perturbed states.
`tests/wheel_model_consistency_test.cpp` passed: maximum equation error 1.07568e-10, maximum normalized AD Jacobian error 1.18102e-08, and minimum singular value of the 23-by-30 input-equality Jacobian 0.0715591.
Finite differences are used only for testing; production derivatives remain CppAD generated.
No further defect was found in these tested equations; this finite audit is not a proof for arbitrary tilt, changing ground normals, flight or single support.

The scan found and corrected two initialization/playback inconsistencies:

- `WbIdInitializer` now seeds each supporting wheel moment as `rho x force` and adds configured smoothed joint friction to its seed torque.
  The native audit checks its joint RNEA and tire-moment residuals at nonzero velocity and tilt; this is still an initial guess, not a projection onto all base/rolling equalities.
  Wheel-disabled, friction-empty G1/H2 configurations retain the old initializer calculation.
- The optional stand-up exporter used a pre-step lift-off time and omitted the actual lift sample, leaving handover after its last exported sample.
  The regenerated plan ends at its 0.6965 s handover; all earlier position/velocity/effort rows are unchanged and no search/tuning was performed.
  Loading now rejects nonfinite sample values and non-strict timestamps, and GT bring-up uses the base orientation for tilt/gravity hold rather than the rotated IMU-site orientation.
  Estimator-based bring-up retains its alignment assumption; full-stack stand-up remains unvalidated and disabled by default.

Six local Python tests pass (four GUI, two stand-up export/data), along with the two separate simulator frame tests.
The sourced ROS launch suite passes six of seven tests; its unrelated environment test expects at least one visual, but the user's currently edited `description/urdf/env.urdf.xacro` is empty.
That user edit is preserved and excluded from the commit rather than modifying their scene or weakening the test.

To rerun the native consistency audit from the sourced container workspace:

```bash
MAKEFLAGS=-j2 colcon build --symlink-install --packages-select legged_robot_mpc_controller \
  --cmake-target wheel_model_consistency_test \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
./build/legged_robot_mpc_controller/wheel_model_consistency_test \
  src/legged_robot_mpc_controller/description/urdf/robots/upkie/upkie.urdf \
  /root/ocs2_ros2_ws/auto_generated/upkie
```

Use the normal Release build with `BUILD_TESTING=OFF` afterward to install all targets.

The final complete Release build passed in 1 min 45 s, and the native equation/Jacobian audit passed again against the installed libraries.
The following tests were rerun after the initializer and GT bring-up corrections, without parameter changes:

| Container artifact prefix under `/tmp/` | Result | Measurements |
| --- | --- | --- |
| `codex_upkie_final_yaw` | SUCCESS, 17 s | Abrupt +1.5 rad/s request; mean +1.1199 rad/s; max pitch/roll 0.01207/0.00309 rad |
| `codex_upkie_final_push` | SUCCESS, 25 s, actual repository night scene | All four original pulses verified; max pitch 0.18804 rad; final recovery pitch <=0.00401 rad; no actuator saturation |
| `codex_upkie_final_drive` | SUCCESS, 21 s, actual repository night scene | +0.2 m/s request averaged +0.20146 m/s; max pitch/roll 0.01246/0.00076 rad; braking remained balanced |
| `codex_h2_xbody_final_yaw` | SUCCESS, 18 s at requested 80 Hz | +0.3 rad/s request averaged +0.29774 rad/s; max pitch/roll 0.02061/0.04042 rad; translation drift 0.487 m |

Logged actual rate means were 97.46 Hz for Upkie yaw, 97.58 Hz for push, 95.59 Hz for drive, and 77.48 Hz for H2 at its 80 Hz target.
These are VM wall-clock measurements with scheduling outliers, not guaranteed rates; Upkie drive had one 82.11 Hz reporting window.
All final Upkie health windows reported zero solver exceptions and torque-window overruns, but finite equality residuals remain because the controller uses one SQP iteration.
The updated measured-state replay `/tmp/codex_upkie_yaw_replay.png` compares the original fall with the final yaw trial; `/tmp/codex_upkie_final_push_wheeled.png` and `/tmp/codex_upkie_final_yaw_wheeled_tracking.png` were generated and inspected.
The push curves show decaying attitude/velocity responses, positive wheel loads and no saturation; the turn still shows periodic planned-rate ripple and command undertracking, not an exact yaw-tracking solution.
All owned simulations were stopped after these tests; full-stack stand-up and arbitrary-direction pushes remain future validation.
The required simulator fix was pushed as `mujoco_ros2_control` commit `44f395d` on `jazzy`; pull and rebuild it together with this controller checkpoint.


## Status (2026-11-14)

| Milestone | State |
| --- | --- |
| Model import and MJCF/URDF reconciliation | Done |
| Rolling-wheel WB-ID MPC, wheel drive, ground truth (standing spawn) | Works: balance, 0.2 m/s drive and braking in the first run |
| Unmodelled wheel friction (zero-command creep) | Diagnosed; friction model added; comparison against wheel PD started, only the friction-model variant ran (results below) |
| Activation segfault | Root cause found and fixed (hard-coded foot frame names) |
| Flat acceptance after yaw/push fixes | Passed repeated forward/brake, reverse/brake, four complete push sequences and turning tests without falls; final night-scene drive/push repeats also passed; slow +0.3 rad/s turn still undertracks |
| Kneeling idle -> planned stand-up -> MPC | Planned and implemented; never run in the full stack |
| Small symmetric hop | Not started (gait-request topic is ready) |
| Short single support, then trot | Not started |
| Estimator closed loop (linear KF adapted to rolling) | Not started; ground truth only so far |
| G1/H2 regression after the shared-code changes | Passed short flat forward/brake smoke tests and two H2 80 Hz turning tests; turning drift remains and broader regression is open |


## Terminology

Driving with both wheels in rolling contact is double support with no contact switches.
Ascento and wheeled ANYmal (Bjelonic et al.) call it **driving** (hybrid walking-driving when mixed with steps), Xin & Vijayakumar **rolling**, the user's documents **wheel drive**.
This branch uses **wheel drive**.


## Model

| Item | Choice |
| --- | --- |
| Robot | Upkie: hip, knee and wheel per side, six actuators, 5.4605 kg |
| Simulation reference | [mjlab_upkie](https://github.com/MarcDcls/mjlab_upkie) `d789578` MJCF: servos replaced by unit-gear torque motors capped at 16 N m (hip/knee) and 1.7 N m (wheel); [`upkie.xml`](../description/mujoco/robots/upkie/upkie.xml), [`scene.xml`](../description/mujoco/robots/upkie/scene.xml) |
| MPC model | [`upkie.urdf`](../description/urdf/robots/upkie/upkie.urdf), generated from the MJCF by [`generate_upkie_urdf.py`](../description/urdf/robots/upkie/generate_upkie_urdf.py) |
| Agreement | FK 2e-9 m, gravity torques 5e-9 N m, joint mass matrix (with armature) 1e-10, over random poses |
| Passive joint terms | MJCF armature 0.005 kg m^2 (16x the wheel's own spin inertia) and friction loss 0.1 N m on every joint, both now modelled in the MPC |
| Wheels | Scalar revolute joints (nq = nv = 12), excluded from position limits and posture costs; zero wheel position gain (enforced at configure) |
| ros2_control | [`upkie.ros2_control.xacro`](../description/urdf/robots/upkie/upkie.ros2_control.xacro): `effort_pd` on six joints, `base` GT body sensor, `base_imu`, simulation contact sensors on both wheel bodies |
| Nominal posture | Level trunk 0.30 m, knees forward, tire under the CoM: hip -0.6021, knee -0.9655 (right mirrored) |
| Joint signs | [MODEL_SOURCE.md](../description/urdf/robots/upkie/MODEL_SOURCE.md); positive left wheel rolls forward, positive right wheel backward |

The upstream URDF (5.339 kg, 50 mm tire, different inertias and joint ranges) is a different CAD export, so the MPC URDF is generated from the MJCF rather than reconciled by hand.


## Controller changes

### Rolling-wheel contact ([`WbIdWheelContactConstraintCppAd`](../src/mpc/wb_id/constraint/WbIdWheelContactConstraintCppAd.cpp))

The contact frames are the tire centres on the wheel links (`contactParentJointNames` = wheel joints, `frameTranslation` 31.2 mm along the axle); they spin with the wheel but their position does not.
The wrench `[f; m]` stays at the tire centre, so the RNEA rows are unchanged; `m = rho x f` makes `J_h^T [f; m] = J_c^T f`.
Shared kinematics (contact offset `rho`, its rate, material velocity/acceleration) are in [`WheelContactKinematics.h`](../include/legged_robot_mpc_controller/mpc/wb_id/model/WheelContactKinematics.h).

| Term | Rows | Active |
| --- | --- | --- |
| `<tire>_wheelRolling` | longitudinal tread slip (accel + velocity), gap (accel + velocity + position), `m - rho x f` (3) | wheel in contact |
| `wheelLateralNoSlip` | one lateral slip row, the contact-weighted mean over the wheels in contact | any wheel in contact |
| `<tire>_wheelSwingVertical` | tire bottom (centre z - r) follows the swing height spline | wheel in the air |
| `<tire>_zeroWrench` (existing) | zero wrench | wheel in the air |

The lateral row is shared because, with no hip roll, both wheels' lateral rows are the same function of the base motion in symmetric double support; two such equalities made the projected equality system rank deficient.
`wheelContact` replaces `footMotionEquality` and `contactMomentXY`, which must be off.
Friction cone and torque/velocity limits are the existing terms.

### Other changes

| Change | Where | Default (G1/H2 unaffected) |
| --- | --- | --- |
| Reflected rotor inertia in the Pinocchio model (`model.armature`; RNEA/CRBA include it) | URDF `<drivetrain>` `armature`, overridden by `ocs2.model.rotorReflectedInertia`, [createPinocchioModel.cpp](../src/mpc/common/model/createPinocchioModel.cpp) | URDF |
| Joint friction (Coulomb `fc tanh(v / eps)`, optional load-dependent, viscous and Stribeck terms) in the joint RNEA rows and the ID fallback | URDF `<drivetrain>` `friction`, overridden by `ocs2.model.jointFriction` (`coulombEpsilon`, `fc`, `fv`, `kc`, `as`, `vs`), law in [JointFriction.h](../include/legged_robot_mpc_controller/mpc/common/model/JointFriction.h), [WbIdRneaConstraintCppAd.cpp](../src/mpc/wb_id/constraint/WbIdRneaConstraintCppAd.cpp) | empty (separate CppAD library name when on) |
| Wheel joints get +/-inf position bounds and must have zero posture weight | config builder, factory | only with `wheelContact` |
| Arm-swing joints optional (robot without arms) | ModelSettings, builder | 4 names still required when arm swing is on |
| `computeJointTorques` takes the contact frame names (was hard-coded `foot_l/r_contact`: out-of-range read and intermittent segfault on Upkie) | DynamicsHelperFunctions | humanoid names |
| Planned stand-up bring-up for any floating-base source | `bringUp.standUpTrajectoryFile`, `idleSeconds`; controller | empty = humanoid bring-up |
| Height reference restarts at the measured height on the stand-up handover | `WalkingVelocityTarget::requestFilterReset(height)` | unchanged otherwise |
| Gait-request topic: hold a named template instead of the velocity ladder (hop/single-support tests) | `target.gaitTopic` (`/humanoid/gait_command`, `std_msgs/String`, empty = ladder) | subscribed, unused unless published |
| Tracking columns: wheel gap/slip at the contact point, measured wheel normal force and contact | `diagnostics.contactSensorNames`, `~/tracking` | none |
| Stand-up playback feed-forward clamped like the MPC's | `clamp_torque` | n/a |
| Upkie in the launch (`robot_name:=upkie`, GT body `base`) and test harness (`--robot-name upkie`, `--launch-arg`) | [robot.launch.py](../launch/robot.launch.py), [wb_id_walk_test.py](../tests/wb_id_walk_test.py) | n/a |

The torque clamp is the same as H2's: the MPC feed-forward is clamped to `jointTorqueLimits` (URDF efforts 16/1.7 N m), the OCP penalises the same limits, and the MuJoCo motors' `ctrlrange` caps the summed PD + feed-forward.


## Results so far (ground truth, flat, standing spawn, MPC 100 Hz / MRT 1 kHz)

First run, before the friction model ([`tests/wb_id_walk_test.py`](../tests/wb_id_walk_test.py), analysed with [`analyze_wheeled_biped.py`](../tests/tuning/analyze_wheeled_biped.py)):

| Phase | Pitch max | Forward speed | Wheel normal force | Tread slip rms | Solve |
| --- | --- | --- | --- | --- | --- |
| Zero command, 10 s | 0.026 rad | -0.018 m/s (creep) | 26-27 N each | <= 0.04 m/s | 2.7 ms |
| Hold 0.2 m/s, 5 s | 0.021 rad | 0.223 m/s | 25.9-27.5 N | <= 0.005 m/s | 2.8 ms |
| Rest after braking, 8 s | 0.019 rad | +0.021 m/s (creep) | 26.2-27.4 N | <= 0.004 m/s | 2.9 ms |

Both wheels in contact throughout (measured flags 1.000), gap <= 0.3 mm, no effort saturation; verdict SUCCESS.
The spawn landing (now 0.5 mm instead of 2 mm) caused a 0.1 rad yaw change in the first 0.2 s; yaw angle is not tracked in `base_twist`.

### The zero-command creep and the friction model (answers to the user's questions)

**What the creep was.** At zero command the robot did not come to rest: it rolled at a steady 1.8 cm/s backwards (17 cm in 10 s, trunk leaning back 0.015 rad), and after braking at a steady 2 cm/s forwards.
It neither fell nor accelerated.
The MPC's planned velocity equalled the measured one, so it was not a tracking error: every solve planned a correction that did not happen.

**Why.** The MJCF has 0.1 N m Coulomb friction on every joint; the MPC model had none.
A wheeled pendulum balances near standstill with wheel torques of about 0.1 N m, the size of the friction: the MPC commanded +/-0.09 N m and the friction absorbed it.
The robot settled into lean + constant wheel speed + motor torque = friction torque, and an MPC without integral action replans the same thing every time.
With the wheel friction removed from a test scene the creep was 0.002 m/s and the wheel torques about 0.

**How friction enters the MPC.** The joint rows of the inverse-dynamics equality become `M a + h + f_c tanh(v / eps) - tau - J^T W = 0` (`jointFriction.fc` 0.1 N m, `jointFriction.coulombEpsilon` 0.05 rad/s), so the planned motor torque includes friction compensation and the policy feed-forward carries it.
`tanh(0) = 0`: static friction at standstill remains (a few mm of CoM deadband).

**H2 does not model it.** H2's MJCF has friction loss 0.2 N m, armature 0.01 and damping 0.05, but its MPC models none of them.
There it is negligible (hundreds of N m, planted feet, stiff kp 600 servo); on Upkie the wheels run kp 0 with a 1.7 N m budget and balance on ~0.1 N m.

**Should the low-level PD fix it, and do papers control wheel velocity only?**
The MPC sends the planned torque (feed-forward) and the planned joint positions and velocities, which `effort_pd` tracks at 2 kHz.
In the creep the planned wheel speed itself equalled the creep, because every solve restarts from the measured state and the base position is not tracked in `base_twist`; the PD therefore saw no error, and the root cause was the MPC model.
The wheel speed loop is still the right inner loop for errors between solves (friction, bumps, contact transients), so the plan is to use both: friction in the MPC and wheel speed damping.
In the literature the wheels are tracked by velocity (plus torque): wheeled ANYmal (Bjelonic et al.) tracks wheel speeds, Upkie's own MPC balancer commands wheel ground velocity with zero wheel position gain, Ascento's balancer feeds back wheel speed and body pitch.
The planned wheel angle is re-anchored to the measurement at every solve, so a wheel kp would only act within one 10 ms interval and adds stiffness against the rolling the base motion requires; holding position belongs to the MPC (a base position/velocity cost), not to wheel kp, which is why the user's document asks for zero wheel position gain (enforced at configure).

### Friction-model vs wheel-PD comparison (last test)

`tests/tuning/upkie_acceptance_suite.sh` was run (as `/tmp/claude_upkie_suite.sh`, results under `/tmp/claude_upkie_<variant>_{roll,push}_1.*` in the `ros_jazzy` container) for three variants:

| Variant | MPC friction | Wheel kd (N m s/rad) |
| --- | --- | --- |
| `model_only` | 0.1 N m | 0.05 |
| `pd_only` | 0 | 0.3 |
| `both` | 0.1 N m | 0.3 |

Stopped early on the user's request; only `model_only` ran:

| Run | Result |
| --- | --- |
| `model_only` roll+brake | SUCCESS (`/tmp/claude_upkie_model_only_roll_1*`; drift numbers not yet extracted, use `compare_wheeled_biped_runs.py`) |
| `model_only` push (4 pulses in the zero-command phase) | Survived all four pulses and finished every phase: base height 0.300 m throughout, pitch <= 0.01 rad, position within about 6 cm. Yaw swung by up to 0.24 rad during the pushes (open item). The verdict was lost to a harness bug (odometry written after its CSV was closed when a wrench sequence is used), now fixed in `wb_id_walk_test.py` |
| `pd_only`, `both` | Not run |

Servo structure in every variant: wheels kd only (kp 0, damping towards the planned wheel speed), hips and knees kp and kd around the planned trajectory, and the MPC torque feed-forward always on all six joints.


## Planned stand-up (kneeling idle -> MPC), not yet run in the stack

The user's start-up: an idle pose resting on the floor (kneeling on the knee-motor housings and both wheels, as in the Upkie photo), a planned feasible stand-up, then the MPC; the same phase machine as the H2 bring-up.

Kneeling, the CoM stays 5-16 cm ahead of the wheel contacts for every hip/knee configuration that keeps the knees down (knees carry 29-93% of the weight), so a quasi-static stand-up is impossible, and the wheel torque alone (2 x 1.7 N m) only drives the robot forward on its knees.
As in Ascento (an apply-torque phase until the body has the energy to reach upright, then the balancer) and Upkie (open loop until just before the body leaves the floor, then MPC), the stand-up is a planned dynamic push:

1. fold to hip -0.504 / knee -2.687 in 0.533 s (knees fully folded bring the CoM closest to the wheels);
2. push to hip -0.207 / knee -2.196 in 0.377 s with 1.361 N m forward wheel torque: the hips press the knee housings into the floor and the body pivots back about the axle.

The parameters minimise the pendulum's divergent component at knee lift-off, `xi = (x_com - x_wheel) + v_rel / omega`; with `xi ~ 0` the body coasts towards CoM-over-wheel.
Exported plan: handover (knee lift-off) at 0.696 s, xi +0.012 m, pitch -0.71 rad (nose up), pitch rate -0.67 rad/s, CoM height 0.104 m, largest servo command 0.80 of the limits.
[`plan_stand_up.py`](../config/upkie/plan_stand_up.py) (offline, MuJoCo Python) reproduces it and has a `--search` option; output [`stand_up_trajectory.yaml`](../config/upkie/stand_up_trajectory.yaml), idle spawn [`initial_pose.yaml`](../config/upkie/initial_pose.yaml).

Controller flow with `bringUp.standUpTrajectoryFile` set: Passive (idle hold with the plan's gains, `idleSeconds` 3 s) -> StandUp (playback of measured q, v and applied torque from the planning rollout; the MPC starts solving at its start) -> at `handover_time`, if a policy is valid, Blend (`blendSeconds` 0.05) -> Locomotion, with the height reference restarted at the measured height and ramped at 0.1 m/s to 0.30 m; no valid policy -> Fault.
`tiltLimit` is 1.2 rad for Upkie because the trunk leans back 0.71 rad at the handover.

To run (not yet done; minimum height must allow the low crouch):

```bash
python3 src/legged_robot_mpc_controller/tests/wb_id_walk_test.py --robot-name upkie --source ground_truth_state \
  --minimum-height 0.05 --startup-timeout 900 --record-tracking \
  --axis vx --speed 0.05 --hold 1 --ramp 1 --settle 10 --rest 4 \
  --prefix /tmp/upkie_standup
```

Risks to check first: the MPC catching a tucked, back-leaning, low robot (it is the first state the MPC sees with only wheel contacts); the idle settle in the full stack matching the planning rollout (gains 20/0.5, 3 s); the harness's 0.15 s fall detector during the rise.


## Test it yourself

In the `ros_jazzy` container, from `/root/ocs2_ros2_ws` (launch from there: the CppAD cache path `auto_generated/upkie` is relative), after the build below:

```bash
source install/setup.bash
# 1. Wheel drive with the GUI: kneeling spawn, planned stand-up, linear KF in control (all defaults), MuJoCo and
#    RViz windows. The MPC takes over about 5 s after the controller starts; GT is only published for comparison.
ros2 launch legged_robot_mpc_controller robot.launch.py robot_name:=upkie mpc_freq:=200
#    The GUI's forward axis is normalised by maxDisplacementVelocityX (1.0 m/s); keep vy at 0
#    (a wheeled-biped cannot move sideways). Yaw rate turns by differential wheel speed.

# 2. The same from a script instead of the GUI (another terminal):
ros2 topic pub -r 20 /humanoid/walking_velocity_command ocs2_msgs/msg/WalkingVelocityCommand \
  "{linear_velocity_x: 0.2, linear_velocity_y: 0.0, desired_pelvis_height: 0.30, angular_velocity_z: 0.0}"

# 3. Push the base from another terminal after MPC takeover.
SHARE="$(ros2 pkg prefix --share legged_robot_mpc_controller)"
ros2 run legged_robot_mpc_controller push_recovery_test.py \
  --sequence "$SHARE/config/tests/upkie_pitch_push.yaml" --delay 5

# 4. Scripted, headless, logged (one roll+brake and one push run, verdicts printed):
bash src/legged_robot_mpc_controller/tests/tuning/upkie_acceptance_suite.sh mine 1
python3 src/legged_robot_mpc_controller/tests/tuning/analyze_wheeled_biped.py /tmp/upkie_mine_roll_1 --plot

# 5. Kneeling idle -> planned stand-up -> MPC (not yet validated): see "Planned stand-up" below.
```

Do not run two simulations at once (shared topic names).
On the GUI the height slider is absolute; the Upkie nominal is 0.30 m and the range is `minBaseHeight`/`maxBaseHeight`, 0.22-0.33 m.


## How to build and test

Container `ros_jazzy` on the Parallels VM; sources from the Mac at `/root/src`; workspace `/root/ocs2_ros2_ws`.

```bash
cd /root/ocs2_ros2_ws && source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --symlink-install --packages-select legged_robot_mpc_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
# manual run (standing spawn, ground truth)
ros2 launch legged_robot_mpc_controller robot.launch.py robot_name:=upkie mpc_freq:=200 mrt_freq:=1000 \
  floating_base_source:=ground_truth_state floating_base_estimator:=none rviz:=true mujoco_headless:=false
# acceptance suite: TAG N [extra harness args]; results /tmp/upkie_<TAG>_{roll,push}_<i>.*
bash src/legged_robot_mpc_controller/tests/tuning/upkie_acceptance_suite.sh m1 3 \
  --launch-prefix "gdb -batch -ex run -ex bt --args"
```

Analyse on any machine with numpy/matplotlib: `tests/tuning/analyze_wheeled_biped.py PREFIX --plot` (per phase: pitch, speed, per-joint feed-forward vs applied effort and saturation, wheel normal force/contact, slip, gap, solver residuals) and `tests/tuning/compare_wheeled_biped_runs.py PREFIX...` (drift and push table).
The pitch push sequence is [`config/tests/upkie_pitch_push.yaml`](../config/tests/upkie_pitch_push.yaml): +/-1.5 N m pitch torque and +/-6 N base force pulses of 0.2 s.
A full rebuild takes about 11 minutes (ModelSettings/helper headers are included everywhere); the first launch after a CppAD-relevant change generates the libraries in `auto_generated/upkie/` (about a minute).


## Next steps, in order

Priority from the user: preventing a fall and controlling base pitch/roll comes first; accept height error, unequal leg lengths, yaw error and XY drift when needed.
These are proposed follow-up milestones, not permission to silently expand the control architecture.

| Order | Milestone | Current boundary and next evidence needed |
| --- | --- | --- |
| 1 | Larger asymmetric edges and slow terrain entries | Superseded by "Tire Collision Fix and 20 mm Edge Analysis" at the top: the fall mechanism is identified (slip feedback on a blocked wheel), the tire collision is fixed, and the mesh-tire 20 mm entry climbs but then falls off the strip's side |
| 2 | Broader no-map terrain acceptance | Still untested: more random seeds, reverse traversal, ramp descent/far drop, turns while on the ramp/field, and sudden stops at edges; preserve the passed small-terrain checkpoint |
| 3 | Push-recovery envelope | Only the original +/-1.5 Nm pitch and +/-6 N fore/aft pulses are validated; lateral/yaw pushes, combined disturbances and pushes on unequal-height terrain remain untested |
| 4 | Height envelope without sacrificing balance | Current tests cover 0.26-0.34 m and a height change on a 10 mm split; GUI endpoints 0.22/0.33 m, faster height changes and a range of support-height differences need separate testing |
| 5 | Rolling-contact estimated-state control | Passes in simulation (2026-11-15, top section): wheel-aware linear KF with IMU extrinsics drives the MPC through the full acceptance set; noise-free sensors only, slip gating not added |
| 6 | Kneeling stand-up and handover | Passes on GT and on the estimator (2026-11-15); the catch still crosses the legs for about 0.7 s |
| 7 | Flight/jump | Passes (2026-11-15): 0.15 s flight, 11 mm clearance, in place, repeated and while rolling, on GT and on the estimator |
| 8 | Single support and alternating support | Passes for 0.15 s lifts and alternating lifts at rest and rolling (2026-11-15); a 0.3 s lift reaches 0.073 rad roll |

For item 1, the current model continues to schedule both wheels as supporting even when measured contact is lost, and its contact height/normal is a fixed world plane.
The failing 20 mm trials show zero-load intervals and wheel torque saturation; those are observed symptoms, not a proven sole root cause.
A wheel-aware, per-contact local reference updated from robot pose/encoders is a possible implementation correction if parameter-only tests are exhausted, not an existing capability and not an excuse to supply a GT terrain map.
Do not simply enable the generic `groundHeight.useEstimate`: the current shared foot-height helper averages tire-center frames rather than tread contacts, introducing a tire-radius offset and still not representing separate left/right support heights.
Retain the corrected XBODY simulator feedback and compare failure windows before choosing that change.
The source-independent H2/G1 regression and broader wheel friction-versus-damping calibration also remain open, but do not change their parameters as part of the Upkie-only tuning.


## Traps found

- rclcpp rejects empty YAML lists (`fixedJointNames: []`): omit the key.
- `pkill -f <pattern>` inside `bash -c` matches its own command line (the workspace path contains `ros2`); kill by PID.
- Editing the parameter schema while a build runs leaves the generated header stale; rebuild after.
- The armature is baked into the generated CppAD libraries (set `codegen.recompileLibraries` or clear `auto_generated/upkie` after changing it in the URDF or `rotorReflectedInertia`); the friction coefficients and the wheel gains are parameters (friction on, off, or with `kc` selects a library of its own name).
- Pass the gdb launch prefix as one argument: `--launch-prefix "gdb -batch -ex run -ex bt --args"`.
- Old `mujoco_ros2_control` builds returned principal-inertia/COM twist alongside link pose; rebuild the simulator with the XBODY fix, not only the controller, and sanity-check rates against pose differences.


## Operator Posture FSM (2026-11-21)

Requested: repeatable idle -> stand-up -> MPC -> sit-down -> idle, GUI buttons and DualSense R1 toggle, and a latched fall state without automatic fall recovery.
Upkie now uses `bringUp.autoStart: false`; the operator explicitly requests the first and each subsequent stand-up.
The first estimated-state 200 Hz trial stood up and drove successfully, but directly interpolating the legs from standing to the kneeling pose tipped the body past the 1.2 rad fall threshold.
That trial is a rejected implementation, not a successful sit-down: `/tmp/codex_upkie_fsm_est.*` in `ros_jazzy` contains its log, pose/joint replay and failure report.
The revised transition keeps MPC balancing while braking and lowering to a controller-only 0.10 m crouch before interpolating to the supported idle pose.
The normal GUI/joystick height range remains unchanged; the internal crouch override is not an operator command or a change to balance weights.
The worker acknowledges a pause before MRT policies are cleared; restarting uses current observations and a worker-side warm-start reset rather than an old cycle's plan.
Stand-up, sit-down and toggle requests are rejected in intermediate and terminal states rather than queued.
DualSense R1 is SDL button 10, edge-triggered, requires L2 released, neutral sticks and L1/D-pad/Circle released; holding R1 across startup or a blocked press never triggers later.
The teleop profile enables these requests only for a controller with a stand-up trajectory; existing humanoid motion mapping is unchanged.
All 80 teleop checks currently pass, including actual isolated DDS service requests and the L2/Center regression cases.
The final Release build passed in 1 min 49 s; only existing compiler warnings remain, and no CppAD model regeneration was needed.
The kneeling interpolation masks out zero-position-gain joints, so free wheel angles never become a wheel-speed return target.
Missing joint state or trunk attitude latches Fault; excessive trunk tilt latches Fallen even in planned idle, and both immediately disable operator commands, pause solves, zero position gains and feedforward, and retain velocity damping.
Lifecycle-inactive controllers refuse posture requests.

### Acceptance

| Trial | Result | Evidence |
| --- | --- | --- |
| Estimated state, real adapter with synthetic R1/L2, 200 Hz MPC target | Three full stand/drive/sit/idle cycles passed | `/tmp/codex_upkie_fsm_final.{out,log,json,replay.json}` in `ros_jazzy` |
| Deliberate lateral 150 N, 0.5 s pulse after those cycles | Fallen latched; stand_up, sit_down and toggle_stand all refused; no automatic retry | Same final trial |
| Ground-truth state, final binary, direct services | Two cycles passed | `/tmp/codex_upkie_fsm_gt_final.*` |
| GUI buttons, launch selection and GUI height mapping | 17 checks passed under isolated Xvfb/DDS | `tests/test_base_command_posture.py`, GUI/launch tests |
| Package layout, launch, startup/solver contracts, Upkie assets and GUI mapping | 40 passed, one optional Python-MuJoCo check skipped in the container | Focused pytest run |

The final estimated-state run's maximum locomotion-labelled tilt was 0.450 rad including the dynamic catches; braking stayed below 0.005 rad and MPC lowering below 0.064 rad.
Kneeling reached a maximum 0.914 rad trunk lean, below the unchanged 1.2 rad fall threshold, and settled on the supported idle pose.
The ground-truth comparison's maximum locomotion-labelled tilt was 0.286 rad.
The deliberately forced fall is excluded from these normal-cycle statistics.
The final estimated replay was rendered with MuJoCo 3.13 and visually inspected: `/tmp/codex_upkie_fsm_final.png` on the Mac shows balanced lowering, supported kneeling and successful re-stand.
Earlier direct-fold and intermediate build artifacts are retained only as diagnostics, not as accepted implementations.
Robot state and Joy are independent DDS topics; the controller's service-side phase check is authoritative even if a client's state display is one heartbeat behind.

### Run and Remaining Limits

See [Upkie posture control](./upkie_posture_control.md) for the current GUI/joystick mapping, services, parameters and repeatable test commands.
The interactive default waits for an explicit Stand Up request; `wb_id_walk_test.py` opts automated locomotion tests into first-cycle auto-start.
No balance weights, contact equations, robot descriptions, simulator code or OCS2 stack were changed for this feature.
Sit-down has been validated on flat ground, not slopes, steps, unequal support heights or physical hardware.
The real PS5 device still needs user acceptance; synthetic Joy tests cover the actual teleop and service paths, not USB/Bluetooth transport.
There is no fall-recovery phase: manually restore supported idle before resetting the controller, or reset the simulation.
After validation, the user requested committing and pushing the MPC changes on `feat/wheeled_biped` and the companion teleop changes on `main`.
The final install refresh rebuilt both packages successfully in 3.18 s.
All 80 teleop checks passed again after adding held-R1 reconnect protection and validating heartbeat-before-edge ordering in the isolated service test.
All owned simulator/test processes were stopped; no robot launch was left running.

Suggested MPC commit message: `feat(upkie): add repeatable operator stand/sit FSM and latched fall handling`.
Suggested teleop commit message: `feat: add guarded DualSense R1 posture requests for Upkie`.


## Real Hardware Readiness Handoff (2026-11-21)

The user requested recording the missing pieces for future physical Upkie validation, without implementing them now.
The dedicated [hardware validation handoff](./design_notes/wheeled_biped/upkie_hardware_validation_handoff.md) records blockers, checkpoint code references, upstream interfaces, validation order and required evidence.
The current FSM is simulation-validated, not hardware-ready: there is no real Upkie hardware backend selected by the shipped description.
Critical follow-up items are hardware stop/watchdog semantics, full actuator-command limits, feedback freshness, MPC readiness before push-off, physically validated handover/support guards and real model/servo calibration.
In particular, audit deactivation's zero position commands with retained servo gains before connecting a backend that could continue executing them.
The existing simulation-parameter checkpoint is unchanged; no hardware behavior, build or physical test was added for this documentation-only update.


## Square Posture Toggle (2026-11-21)

The user requested moving stand-up/sit-down from DualSense R1 to Square, followed by tests and pushes of both repositories.
The teleop node default and YAML are now `button_posture: 2`, matching the standard game_controller_node Square mapping.
The current operator guides, parameter comments and synthetic-Joy cycle harness use Square; earlier R1 acceptance results above remain historical.
No native controller FSM, MPC model, cost, constraint, servo tuning or GUI button behavior changed.
Both packages built successfully; all 82 teleop checks passed, including default Square, explicit mapping override and inactive-other-button coverage.
Two estimated-state Square-driven stand/drive/sit cycles passed at a 200 Hz MPC target, with maximum locomotion-labelled tilt 0.07047 rad.
Both cycles returned to idle, and transitional posture requests were refused.
The simulation was stopped after acceptance; artifacts are `/tmp/codex_upkie_square.*` in `ros_jazzy`.
The test uses synthetic Joy through the real teleop service path, not a physical gamepad or real hardware.
The user requested committing and pushing both repositories after testing.


## Circle Unassigned (2026-11-22)

The user removed Circle's function in the shared teleop adapter and reserved the button for future use.
Current operator guides no longer describe a Circle stop or require Circle release for Square.
Release L2 to stop driving while retaining the height command and MPC balance.
Square stand/sit, L1 Center, native controller FSM and MPC tuning are unchanged.
Previous Circle references in earlier checkpoint results are historical.
The shared teleop package built and passed all 82 checks in both the OCS2 and TurboMPC workspaces; no native MPC changes or robot simulation were required.


## Trunk Roll from the Joystick (2026-11-27)

Upkie and Pineapple lean the trunk on command: D-pad left/right with L2 held (0.3 rad/s, up to `maxBaseRoll` 0.25 /
0.3 rad, held on L2 release, levelled by L1 and by any stand-up, sit-down or fall), or `geometry_msgs/Vector3` on
`/humanoid/base_orientation_command` (x roll, y pitch, command frame). As on other wheel-legged robots (DIABLO, patented
leg-length roll controllers), the roll comes from the leg-length difference: the base reference takes the commanded
roll (it was fixed at 0) and each leg takes the posture-table row of its own hip height, h +- `rollLegHalfWidth` *
sin(roll). Off by default (G1, H2 unchanged); pitch has the command path but is not enabled yet.
Headless: topic +-0.2 rad tracked to 0.195 (Upkie) and 0.201 (Pineapple), height held; synthetic-DualSense D-pad to
0.175 / 0.181 rad and back to level on L1; posture cycles with the forced fall still pass.
Design, parameters, results and sources: [base_orientation_control.md](base_orientation_control.md).

## Right-stick Pitch (2026-11-28)

The user requested pitch for OCS2 first; TurboMPC is left unchanged.
Upkie/Pineapple now enable `ocs2.reference.maxBasePitch: 0.2`; existing roll limits, baseOrientationRate, costs, constraints, dynamics and posture tables are unchanged.
The shared teleop integrates right-stick forward/back (SDL axis 3) at up to 0.3 rad/s with L2 held, with the existing signed-power stick curve.
Neutral stick or released L2 holds the pitch target; L1 with L2 released levels both tilt axes and resets height.
Pitch-stick neutrality participates in L2 arming and Square stand/sit guards, and both axes reset outside locomotion.
The profile reads the pitch limit from the selected robot's YAML; absent/zero limits keep pitch disabled, so G1/H2 do not change.
The initial expectation that pitch would require a new compensated joint-posture reference was not borne out by testing: the existing joint posture objective is soft, so MPC can adjust hip/thigh/knee joints to balance the commanded pitch.
Do not add a separate IK or modify locomotion tuning without evidence of a failing case.
The teleop and OCS2 legged MPC Release builds passed in `ros_jazzy`, and all 63 teleop checks passed (including pitch-only DDS output and lifecycle resets).
Nine targeted controller launch/GUI/posture-table checks passed; one GUI check was skipped because the run had no display.
Initial headless synthetic-joystick tests with wheel-aware linear KF feedback and requested MPC 200 Hz passed stand-up, +-0.2 rad pitch, hold on release, combined tilt, L1 level and sit-down on both robots.
Pineapple settled at +0.1947/-0.1944 rad, Upkie at -0.1964/+0.1964 rad in the base frame (Upkie's command frame is rotated by pi).
The final Pineapple repeat also passed combined roll 0.3 rad, pitch 0.1 rad and physical forward speed 0.1 m/s (settled roll 0.3012, pitch 0.0981 rad).
The final Upkie repeat also passed the 0.1 m/s command with combined tilt (base-frame roll -0.2442, pitch -0.0994 rad for command-frame +0.25/+0.10), then leveled and returned to idle.
Final pitch-only means were Upkie -0.1967/+0.1949 rad and Pineapple +0.1943/-0.1946 rad for command-frame +0.2/-0.2.
All test processes were stopped; no build or simulation was left running.
The user subsequently requested committing and pushing both the OCS2 controller and shared teleop changes.
Artifacts in `ros_jazzy`: `/tmp/codex_pitch_pineapple*` and `/tmp/codex_pitch_upkie*` (`.json`, `.replay.json`, `.xml`, `.log`).
Repeat using `tests/base_orientation_test.py`; the documented commands select a separate ROS domain and stop only their own launch/teleop process groups.
Physical joystick, hardware, terrain and stepping while tilted remain untested; these flat-ground runs are not a guarantee for those cases.

## D-pad Tilt and Stick Height Remap (2026-11-28)

The user changed the joystick binding: D-pad left/right controls roll, up/down controls pitch, and right-stick forward/back raises/lowers body height.
This supersedes the earlier right-stick pitch binding; the body orientation topic and native MPC model/tuning are unchanged.
The shared teleop now uses `height_axis_threshold: 0.3`, with zero height rate within the deadband and a continuous linear ramp to `height_rate` above it.
L2 arming and Square stand/sit require the height stick inside that same deadband and active tilt buttons released; L1 Center behavior is unchanged.
The teleop Release build and initial 67 checks passed, and the simulation harness now tests the actual D-pad mapping and stick-height deadband/2 cm rise as well as combined tilt/driving, leveling and sit-down.
Pineapple passed: settled pitch +0.1946/-0.1946 rad for +-0.2 rad commands, combined roll/pitch +0.3013/+0.0980 rad for +0.3/+0.1 commands while driving, and height 0.38068 m for a 0.38000 m command.
Artifacts are `/tmp/codex_dpad_pineapple*` and `/tmp/codex_dpad_upkie*` in `ros_jazzy`; no TurboMPC code or build was changed.
The operator docs and robot YAML comments now describe the new binding; earlier measurements in the pitch validation section remain historical.
Final verification: all 68 teleop checks pass, including the shipped-mapping regression; both simulation runs passed and all owned test processes were stopped.
Upkie settled at base pitch -0.1967/+0.1958 rad for command-frame +0.2/-0.2, combined roll/pitch -0.2434/-0.1001 rad while driving, and height 0.26485 m for a 0.26500 m target.
No native MPC code, solver settings, tuning values or GUI behavior changed; only shared teleop logic, OCS2 comments/docs and its simulation regression were updated.
Suggested OCS2 commit message: `docs: update joystick tilt and height mapping with simulation regression`.

## Pineapple Robot Split (2026-11-28)

The final robot names are `pineapple` (arm-free, 10.92 kg) and `pineapple_manipulator` (original arm-equipped, 14.919995 kg).
`pineapple_arm` names only the reusable arm/gripper module (3.999995 kg), not a runnable robot.
Shared MuJoCo components live in `common/pineapple` and `common/pineapple_arm`; both robot scene entry points include `common/scenes/pineapple_scene.xml` and the same terrain modules.
The shared URDF generator expands those includes, and each robot has matching URDF, ros2_control, initial poses and controller config.
The original six locked arm joints mean both MPCs still optimize eight leg/wheel joints: 28 states and 34 inputs.
All numeric controller, solver, cost, constraint, servo, gait, command-bound and posture settings remain the original baseline; a regression compares both configs.
The arm-free URDF removes arm mass/inertia, and its generated-library path adds `chassis_only` so historical arm-equipped `pineapple` caches cannot be loaded.
The arm-equipped assembly matched the saved original MuJoCo model's inertias, joint properties, mass matrix, bias forces and CoM over 20 random states to numerical precision.
The original TO tooling now lives under `config/pineapple_manipulator/stand_up_to`; the arm-free stand-up YAML is a relative symlink to the unchanged original export.
The TO SHA-256 remains `65008be561ffbd77acb0e0b348a7dc290841cc96fc52c10ae3746718290c1136`.
No stand-up TO or posture table was regenerated: reusing the old references on the lighter arm-free robot is the user's requested modeling-error baseline.
Both Release packages built with tests enabled; the controller Python suite passed 161 tests with 16 skips and teleop passed all 68 checks.
Local MuJoCo model/generator checks also passed: 15 Pineapple tests and 16 scene-layout checks (four scene-layout checks skipped without xacro).
The arm-equipped robot passed one synthetic-joystick stand/short-drive/sit cycle with wheel-aware KF feedback at requested MPC 200 Hz; maximum locomotion tilt was 0.03267 rad.
The arm-free robot passed Square stand-up and eight seconds of MPC balance, maximum locomotion tilt 0.01562 rad.
As requested, stop there for the arm-free variant: no drive, terrain, push, full sit-down acceptance or tuning before the user tests it.
Artifacts in `ros_jazzy`: `/tmp/codex_pineapple_manipulator_split.*` and `/tmp/codex_pineapple_armless_baseline.*`.
All owned test launches were stopped; no robot simulation is left running.
Operator commands, including both gauntlet scenes, are in `docs/pineapple.md`; historical terrain/robustness results there apply to the original arm-equipped robot only.
The shared teleop launch accepts the new full-robot name; no teleop mapping, TurboMPC code, GIF, website or media caption changed.
The user requested no commit or push for this task; changes remain local for acceptance.
Future work only after user feedback: arm-free stand-up/sit-down acceptance, terrain/gait tests, and optionally a new balanced posture table and contact-aware stand-up TO before tuning MPC.
Suggested future commit message: `feat(pineapple): split arm-free and manipulator robots into shared model modules`.
After reviewing the completion summary and gauntlet commands, the user requested committing and pushing this checkpoint on `main` in both the controller and companion teleop repositories.
No additional simulation or tuning was performed for that publication request; raw videos and GIFs are excluded.

## Arm-free Pineapple Stand-up TO (2026-11-28, In Progress)

The user requested a new arm-free stand-up TO and a push after validation, superseding the inherited-trajectory baseline for stand-up only.
Keep locomotion MPC settings and the original manipulator trajectory unchanged.
The existing two-phase formulation already models the correct seated supports (base seat edge plus tires, then tires only); no new contact formulation is required.
At the 0.30 m terminal height, the arm-free balanced thigh/calf angles are 1.149477/-1.938803 rad versus 1.105960/-1.949246 rad with the arm.
Only the TO endpoint uses this freshly computed static posture; the shipped locomotion posture table is not regenerated.
The existing TO tools are being extended to select either physical model, omit absent arm joints/clearance frames, and prevent a candidate export from following the old shared YAML symlink.
The arm-free regeneration entry point delegates to those shared tools with separate generated models, candidates and seed/export paths.
Validation will include Pinocchio/MuJoCo dynamics and CoM parity, offline stand-up/sit-down replay, and estimated-state ROS posture cycles before installation.
The arm-free Pinocchio/CasADi model passed inverse-dynamics and CoM parity against MuJoCo 3.13.0 at five perturbed 3D states, matching the ROS simulator version.
The initial solves seeded from the old trajectory reached local infeasibility at seat-contact path equalities (about 0.021 m), not a dynamics-parity failure; longer phase bounds did not fix it.
Those candidates were rejected without replacing either shipped trajectory; initialization is being examined before relaxing any physical constraint.
The infeasible iterates saturated the old 0.25 m backward-travel bound and 8 rad/s wheel-speed bound with modest joint torques; the arm-equipped seed already used 0.232 m of that travel allowance.
An aligned warm start and a redundant seated-pitch bound did not resolve the local infeasibility; the redundant bound was removed.
The next candidate permits more offline stand-up travel and longer phases while retaining the same contact, friction, collision-clearance and torque constraints; locomotion MPC remains unchanged.

### Paused at User Request

The user requested pausing this work and will explicitly ask to resume; do not continue optimization or robot tests until then.
The 0.40 m travel / 2.5 s phase-cap trial also failed feasibility at seat-contact equalities, so neither longer duration nor more travel alone resolves the issue.
All rejected candidates remain outside the repository under `/tmp/codex_pineapple_to` in `ros_jazzy`; the shipped arm-free YAML is still the original relative symlink, and the manipulator export is unchanged.
No new TO was installed, no locomotion MPC parameters were changed, and no commits or pushes were made for this task.
The shared exporter builds successfully; both variants passed five-state Pinocchio/CasADi versus MuJoCo dynamics/CoM parity.
The shared rollout/model regression passed seven checks and the original manipulator model/config regression passed nine checks locally.
Current local edits add dual-robot selection to shared offline tools, an arm-free regeneration wrapper, safe symlink replacement on installation, configurable offline travel allowance, rejection diagnostics and a model-selection regression.
On resume, first inspect the failed solutions' last seated nodes and seat-contact assumptions: failures favor forward pitch and an already-lifted rear seat while the prescribed rear-seat contact is still required.
Determine whether the arm-free robot needs a different support transition (for example rear seat to front seat before tire-only support), or a better feasible initialization, rather than simply relaxing physical constraints.
Temporary aligned-seed generator on the Mac: `/tmp/codex_pineapple_warm_start.py`; dynamics build in the container: `/tmp/codex_pineapple_to_build`; dependency environment: `/root/upkie_stand_up/env`.
No accepted replacement exists yet: next required stages remain a feasible solve, offline stand/sit replay, estimated-state ROS posture-cycle acceptance, documentation updates, and only then the requested commit/push.

### Resumed Investigation

The user resumed the task and requested a push after completion.
Selecting the lower seat edge during rocking did not produce a feasible solve; that experimental model change was removed, retaining the original rear-seat/tire contact formulation.
Increasing the initial-pose envelope and softening the terminal static joint target also failed to resolve the seated-path violation; neither is an accepted setting.
A warm-start issue was found: the old implementation replaced saved phase durations with the upper bounds and rescaled velocities/accelerations with a jump at the contact switch.
Warm starts now preserve saved durations within the allowed bounds, retaining derivatives when those durations are unchanged; this is being tested before adopting more contact phases or looser constraints.
The stored manipulator seed was evaluated against the shared tools and still matches its original contact geometry and inverse dynamics, ruling out a module-refactor dynamics regression.
Preserving warm timing reduced the aligned seed's initial violation from 0.64 to 0.0455, but did not alone recover a feasible full-mass-change solve.
An external continuation script gradually blends the locked-arm and arm-free inertias, settled-pose envelope and exact static endpoint; intermediate trial files stay in `/tmp`, and only the exact final arm-free model may be exported.
The intermediate endpoint must be solved for the blended model's actual CoM, not linearly interpolated joint angles: the latter creates an incompatible hard terminal static-balance condition.
The exact-Hessian runs show large regularization and MUMPS memory reallocations; a separate L-BFGS Hessian trial retains analytic derivatives and all physical constraints to test conditioning.
Temporary scripts on the Mac are `/tmp/codex_pineapple_continuation.py` and `/tmp/codex_pineapple_lbfgs.py`; neither is a runtime controller change.
Further rejected probes included an explicit front-seat phase, a 2 mm/s tread-speed tolerance and temporary supported-idle hip offsets; none was accepted or installed.
At a fixed static terminal posture, the base pitch-balance equality is dependent on terminal force balance and the already fixed balanced geometry.
Removing only that dependent terminal NLP row, while rechecking all terminal RNEA rows before export, avoids a singular terminal KKT block without discarding physical balance.
With the timing fix, exact intermediate static endpoints, correctly scaled continuation forces/mass and the terminal rank fix, continuation reached feasible 5%, 10% and 15% arm-removal stages.
The 15% stage returned `Solve_Succeeded` with maximum constraint violation 8.78e-7; later stages are still being solved.
The continuation uses the original two phases, exact rolling, original initial-pose envelope, original hard terminal posture and original travel/torque/clearance limits; no physical relaxation has been accepted.
At 35% removal, a 5% model step stalled near the active initial-pose envelope and minimum phase duration; continuation was restarted with 1% steps and saved constraint multipliers for proper primal/dual warm starts.
The arm-free offline initial-reference envelope is now 6 mm in height, 0.04 rad in pitch, 0.01 rad in roll and 0.06 rad per joint, with XY and heading still anchored exactly.
This allows a nearby supported nominal fold despite the lighter robot's idle servo deflection; it does not change the actual idle pose, servo gains or locomotion MPC, and must be validated by replay from the actual settled robot.
The manipulator retains its original initial-reference envelope and shipped trajectory.
The 35% stage then returned `Solve_Succeeded` with maximum violation 8.29e-7; exact rolling, two phases, terminal static posture and physical bounds remain unchanged.
Clearing the Opti callback after each solve breaks a callback/Opti reference cycle observed to retain multiple large NLPs during continuation.
Rejected experimental front-seat, slip, free-terminal and idle-offset options have been removed from the repository code.

### Continuation Timing Check

Continuation reached 47% arm removal with all physical constraints satisfied, then stalled at a 12.6 micrometre seated-gap residual at 48%.
The preceding feasible path saturated the 0.40 m travel allowance and wheel-speed bounds, with phase durations at the old 0.5/1.5 s bounds.
Allowing 0.25--2.5 s per phase recovered `Solve_Succeeded` at 47% and 48%, with maximum violations below 8e-7.
Those solutions use a shorter seated phase (0.25 s) and a longer rise (about 1.7--1.8 s), rather than requiring extra contact slip or weaker inverse dynamics.
These remain intermediate virtual-mass solutions, not deployable exports; the physical arm-free model and estimated-state posture cycles still require validation.

### Physical Arm-free Candidate

A sagittal-plane parameterization converged on the physical 10.92 kg robot in 83 iterations (about 2.3 s), with maximum NLP violation 3.25e-8 and full normalized RNEA residual below 8e-11.
It fixes only the offline reference's roll, heading and hip abduction, and uses matching left/right thigh, calf and wheel angles; the runtime MPC remains fully three-dimensional.
Full independent tire and seat contact checks confirmed XY no-slip errors below 3e-11, including rows omitted from the NLP as analytic duplicates.
The successful maneuver needs a shorter allowed seat phase (0.05 s minimum) and wider offline velocity/acceleration allowances; none of these bounds is a runtime MPC tuning change.
Its durations are about 0.090/1.430 s, handover 0.948 s, and backward displacement 0.40 m.
Ground-truth offline stand-up replay reached handover at 0.265 m and 0.005 rad tilt, with peak motor usage below 32%.
The first estimated-state ROS cycle stood successfully and held MPC balance below 0.003 rad tilt, but the reverse plan failed the sit-down rest guard.
The original 1e-5 LQR contact regularization produced a maximum reverse gain near 11,545; changing only the arm-free LQR linearization's regularization to 1e-3 reduced it to 83.
This does not soften the TO's exact contact or inverse-dynamics constraints; the full contact Jacobian was checked and has full row rank along this candidate.
With the new gains, offline sit-down settled at 0.030 m with negligible residual speed, maximum tilt 0.209 rad, and peak motor use below 33%; the subsequent estimated-state ROS stand/drive/sit cycle passed.
The shared production tool regenerated this candidate with `Solve_Succeeded` in 17 iterations, and its own accepted seed then regenerated it in two iterations.
The Release controller build passed; three joystick cycles plus the forced-fall latch check are being completed before installation.
An additional audit found the inherited offline calf bound (-3.26 rad) is slightly beyond the URDF/MJCF stop (-3.229 rad); a candidate using the actual joint ranges is being checked before final acceptance.

### Installed and Validated

The final arm-free TO uses the actual bounded MJCF joint ranges, including the -3.229 rad calf stop; unlimited wheels retain free angles.
The first range-audit probes incorrectly treated MuJoCo's unlimited-wheel `[0, 0]` ranges as fixed limits and were rejected; honoring `jnt_limited` corrected that probe error.
Its initial-reference envelope is 10 mm height, 0.07 rad pitch, 0.01 rad roll, 0.06 rad hips and 0.15 rad thigh/calf/wheel, checked against the actual settled pose before export.
The final offline forward/height/pitch/thigh/calf/wheel speed bounds are `[1, 1, 3, 5.5, 6, 15]`, and acceleration bounds `[10, 12, 30, 50, 50, 100]`; these do not change runtime MPC settings.
The production generator returned `Solve_Succeeded` with maximum violation 3.23e-8, durations 0.069317/1.216736 s, warm-up 0.373501 s and handover 0.799359 s.
The accepted full-state seed is stored in `config/pineapple/stand_up_seed.json`, and the old trajectory symlink has been replaced with this robot's own export.
The final export's three synthetic-joystick stand/short-drive/sit cycles and forced-fall latch check passed using the wheel-aware KF at requested MPC 200 Hz; maximum locomotion tilt was 0.008824 rad.
Artifact prefix in `ros_jazzy`: `/tmp/codex_pineapple_deploy_cycles`, with the exact candidate and raw solution under `/tmp/codex_pineapple_to/candidate_deploy.yaml` and `solution_deploy.json`.
The installer checked the robot name and passing report's candidate SHA-256 before installing; no force-install bypass was used.
Offline stand-up reached handover near 0.256 m with 0.006 rad tilt and about 36% peak motor use; reverse playback settled near 0.030 m, residual speed 0.001, maximum tilt 0.211 rad and about 34% motor use.
The manipulator's original trajectory SHA-256 is still `65008be561ffbd77acb0e0b348a7dc290841cc96fc52c10ae3746718290c1136`.
Its separate synthetic-joystick stand/short-drive/sit regression passed, maximum locomotion tilt 0.026565 rad; artifact prefix `/tmp/codex_pineapple_manipulator_regression`.
Release build passed; all eight native C++ regression tests passed; the sourced ROS Python suite passed 163 tests with 17 skips; all 18 local Pineapple tests passed with MuJoCo available.
No locomotion MPC weights, constraints, command bounds, posture tables, low-level servo gains, runtime FSM or robot description were changed for this task.
Remaining scope: user terrain/gait evaluation of the arm-free robot, optional arm-free locomotion/posture tuning only after feedback, and real-hardware validation; flat posture-cycle success is not terrain or hardware acceptance.
The new TO is a stationary flat-floor maneuver with about 0.40 m backward reference travel; keep sufficient clear space behind the robot.
Regeneration commands and scope are documented in `docs/pineapple.md`; use `config/pineapple/regenerate.sh` with phase cap `2.5`, and set `WS` to the built ROS workspace for `check`.

### Pineapple Family GIF Viewport Crop

At the user's request, the existing manipulator gauntlet GIF is cropped instead of painting over its RViz sidebar arrow.
Removing 32 pixels from each side changes the asset from 400x450 to 336x450; both stacked halves now exclude the narrow RViz/MuJoCo side strips and the arrow.
All 361 frames were checked against the exact corresponding source crop: retained pixels, frame delays, 36.1 s duration and infinite looping are unchanged.
README and both website references use 84% image width inside their existing columns, preserving the previous display height and alignment with Upkie and the about-page MPC GIFs without distortion.
The filename remains `pineapple_gauntlet.gif`, with a new cache-busting query; no raw video is committed.

### Pineapple Dedicated Jump Bring-up (2026-11-29)

The user redirected the task from gauntlet/posture tuning to a natural arm-free Pineapple jump with at least 0.30 m measured rise, ideally 0.40--0.50 m.
The worktree was clean at this restart; the user's latest walk/trot settings and old posture table were retained rather than replaying prior uncommitted tuning changes.
No old gauntlet test remained active; four preexisting robot_state_publishers and the user's joint-effort echo were left alone.
The current baseline jump template (0.50 s stance, 0.25 s flight, 0.30 m swingHeight) survived a 14 s flat run but raised the base only 35--58 mm locally, versus estimated tire clearance of 145--161 mm.
Its artifact prefix is `/tmp/codex_pineapple_jump/baseline/jump_place` in `ros_jazzy`; the contact/height plot is `jump_place_flight.png`.
The implementation candidate separates the one-shot jump request from periodic gait selection and adds crouch, thrust, ballistic flight, landing compression and recovery references without changing locomotion costs or physical actuator bounds.
During dedicated flight only, the ordinary wheel swing vertical equality is disabled; RNEA and zero contact wrenches remain active.
The trajectory is a soft reference, not an offline torque-feasible TO; closed-loop feasibility and landing remain to be measured.
Sources, equations and progress are in `docs/pineapple_jump.md`.
The first Release build passed in about eight minutes, and the standalone jump-reference continuity/finite-difference test passed in the container.
`one_shot_v1/jump_place` survived: GT base rise 0.29924 m, CoM rise 0.26393 m, simultaneous tire clearance 0.18098 m, physical flight about 0.39 s, max estimated tilt 0.06291 rad, worker near 190 Hz.
It is not accepted because planned calf torque reached 48 N m, actual hip/wheel torque saturated and calf speed reached 23.46 rad/s against a 6.28 rad/s URDF limit.
The first replay shows overly extended flight legs; `/tmp/codex_pineapple_jump_sweep.py` tests stronger posture/vertical-velocity tracking and altered impulse timing, with a stronger-barrier ablation, sequentially and without changing the shipped locomotion weights.
The all-phase stronger-tracking `tuck` trial fell, as did the longer-thrust/deeper-crouch trial; neither is accepted.
The revised `impulse` trial reached 0.338 m GT base rise / 0.354 m wheel clearance and recovered, but pitched 0.309 rad and saturated motors.
Its `bounded` ablation (torque mu 1.0, velocity mu 0.3) reached 0.335 m / 0.358 m and recovered with 0.235 rad tilt, but still planned hip torque up to 47.3 N m versus 27 and calf speed up to 24.4 rad/s versus 6.28.
These are simulator height/landing successes, not full motor-envelope validation; the analysis separates those claims.
Jump-only objective and barrier scaling are being installed to preserve original locomotion weights; the generic wrapper delegates to OCS2's existing relaxed barrier and scales value/first/second derivatives identically.
A reference audit found that demanding a ballistic base while also retracting moving leg masses is inconsistent with a ballistic whole-body CoM.
The next candidate corrects flight base height by the full-model CoM-offset change from takeoff posture, and base vertical velocity by the internal CoM-offset rate; Pinocchio supplies both.
This avoids fighting the tuck with the height objective, while retaining the same nonlinear full-body inverse-dynamics constraints.
The CoM-corrected jump with scoped costs (`com_v2`) reached 0.372 m GT base rise and 0.339 m tire clearance, recovered with 0.067 rad tilt, and removed the earlier large pitch transient.
Torque/velocity barrier ablations, a three-SQP-iteration ablation and earlier takeoff all landed; stronger velocity penalties reduced tire retraction without enforcing the URDF speed limits.
The 500-times torque barrier (`torque500`) kept sampled planned torque within all joint bounds while giving 0.377 m base rise, 0.297 m simultaneous wheel clearance and 0.063 rad GT tilt.
The current repeated candidate uses that torque barrier and a 0.36 m rather than 0.35 m requested rise, to add clearance margin; no ordinary locomotion weights, actuator limits, low-level gains or stand-up plans changed.
The 0.45 m candidate with torque scale 100 fell after a 0.438 m rise; it is rejected, not a demonstrated 0.40--0.50 m stable jump.
Important remaining limit: measured calf speeds are about 20--29 rad/s against URDF 6.28 rad/s, so even stable torque-limited simulator jumps are not full real-motor-envelope acceptance.
The score now reports height/landing success separately from torque-plan and speed-bound acceptance, rather than labeling a height-only pass fully accepted.
All nine native regressions passed, including CoM-offset velocity finite differences, jump tracking gradients and penalty derivative consistency; sourced Python tests passed 164 with 17 skips, and the teleop profile tests passed 12.
The teleop profile recognizes `reference.jump.activate` without needing a periodic jump template; old template-based robots retain the same button behavior.

### Selected Jump Simulator Checkpoint

The selected `pineapple` configuration is `reference.jump.apexRise: 0.36`, crouch 0.22 m, takeoff 0.40 m, tuck 0.25 m, durations 0.50/0.17/0.30/0.60 s for crouch/thrust/landing/recovery.
The jump-only objective uses vertical-velocity weight 50, posture weights `[50,30,10,0,50,30,10,0]`, torque barrier factor 500 and velocity barrier factor 3.
`jump` is removed from this robot's periodic template names and ladder, but the existing gait-command topic value requests the one-shot maneuver for joystick compatibility.
Three independent estimated-state flat runs passed height/landing and planned/applied torque checks: GT base rise 0.38838/0.38912/0.39987 m, simultaneous wheel clearance 0.30758/0.31383/0.31166 m, physical flight 0.48/0.48/0.49 s and maximum GT tilt 0.06262/0.07367/0.05937 rad.
Maximum planned torque fractions were 0.9583/0.9499/0.9641; all sampled applied efforts stayed within the unchanged actuator bounds.
This is NOT full-envelope acceptance: speed ratios were 4.97/4.52/4.86 times URDF bounds, and near-term nonlinear equality SSE peaked around 1.9e4--2.4e4 with dynamics SSE up to 289 during transitions.
MPC advance p95 was 2.51--3.09 ms; worker windows were roughly 168--190 Hz against the 200 Hz request with 100 Hz diagnostics enabled.
Artifact directory: `/tmp/codex_pineapple_jump/repeat36` in `ros_jazzy`; checked-in figure/report: `docs/assets/pineapple_jump_performance.png` and `pineapple_jump_validation.json`.
The real teleop adapter driven by synthetic Joy stood using Square, made exactly three held/rearmed Triangle jumps, then sat back to idle using Square (`/tmp/codex_pineapple_jump/buttons.*`, PASS).
Those three jumps rose 0.3980/0.3942/0.3970 m with maximum GT tilt 0.1309/0.1062/0.1491 rad; holding Triangle for six seconds did not repeat the first jump.
Ordinary locomotion regressions passed 3/3: trot-drive, agile forward/reverse/yaw/height commands and 60 N pushes (`/tmp/codex_pineapple_jump/regression`).
Final start guards require rest, upright attitude, nominal height within 2 cm, support heights within 1 cm, double support and base_twist; a rejected press must be released before retry.
After the last guard-only rebuild, the stationary jump passed and a moving request was rejected while 0.3 m/s driving continued balanced (`final_guards`).
Visual replay was inspected at crouch, apex, landing compression and recovered stance; the ignored Mac video is `demo_videos/pineapple_vertical_jump_test.mp4`.
No robot description, physics, posture table, stand-up/sit-down trajectory, ordinary Q/Qf, low-level gains, estimator, OCS2 stack or Turbo code changed.
Only the shared teleop Python profile/test/docs changed outside this repository, to discover a dedicated jump without a gait template; both packages were built.
No commit or push was requested or performed.

Remaining work before stronger claims: enforce/verify the true motor torque-speed envelope, reduce one-iteration SQP takeoff/landing defects, add contact-timing/impact robustness, then perturbation and non-flat landing tests.
Do not claim a stable 0.45 m jump or hardware readiness; the single 0.45 m request fell despite reaching 0.438 m base rise.
The user can test this simulator checkpoint with the launch and Triangle/topic commands in `docs/pineapple_jump.md`; only Pineapple is enabled by default.
The nonnominal-height guard was additionally tested at a 0.28 m command: it rejected the jump and stayed balanced (`/tmp/codex_pineapple_jump/low_height_guard.*`).
The final Release build of both packages and all nine native tests passed; Python syntax checks for the two new test/analysis scripts passed.
All task-owned simulator, test and teleop processes were stopped before returning the checkpoint; the user's preexisting publishers and joint-state echo were not stopped.


### Foot-clearance Jump (2026-11-29)

The user asked for a jump whose base and tires rise by different amounts and out of phase: the base rises first with the tires on the ground, the tires leave near leg extension and keep rising while the base slows, the base descends first, and the landing compresses below the standing height.
They also asked for no hard joint-velocity constraint (it would change verified behavior; possible later, scoped to the jump), for jump-only cost changes, and for joint speed as low as possible without a bar.

- Reference (`JumpReference.h`): `footClearance` > 0 selects a tire clearance profile $c = C\,p(s/T_f)$ (two quintics, rest to `footPeakPhase`, back to rest) and leg height = corrected base reference - clearance; `touchdownHeight` (legs reach down, shorter and slower flight) and `landingHeight` (compression) are new. All default to the earlier tuck mode. The takeoff speed's CoM correction uses the mid-flight posture. The controller refuses settings whose flight leg height leaves the posture table.
- Bug fix (`WbIdMpcInterface.cpp`): `costs.jump.jointPositions` never reached the legs, because `JointTrackingCost` is built with the arm joints only and arm-free Pineapple has none. The `[50,30,10,0]` weights of the checkpoint above therefore never applied. An all-joint `JointTrackingCost` with zero gains outside the jump window now adds the jump weights to Q during it. Only Pineapple activates `costs.jump`.
- Shipped (`config/pineapple/ros2_controllers.yaml`): apexRise 0.10, crouch 0.20, takeoff 0.30, thrust 0.15 s, footClearance 0.31, footPeakPhase 0.6, touchdownHeight 0.38, landingHeight 0.26; jump weights `[50,300,300,0]` per leg, torque barrier factor 200, velocity barrier factor 3, vertical-velocity weight 50.
- Result, 8 independent starts (5 from the shipped YAML, 3 with identical `--set` values), all passing `foot_jump_checks`: tire clearance 0.286--0.291 m, base rise 0.123--0.127 m, tire apex 0.05--0.06 s after the base apex, landing dip 0.155--0.163 m, touchdown 228--355 N per wheel (tuck mode 642--1096 N), joint speed 2.34--2.53 times the URDF limits (tuck mode 4.44--4.68), calf power 458--575 W (887--989 W), planned/applied torque 0.82--0.97/0.79--0.93, tilt 0.113--0.137 rad (tuck mode 0.057--0.064: the faster leg swing pitches the trunk).
- Joystick cycle (`pineapple_jump_cycle_test.py`, now checking 0.8 `apexRise` of base rise in foot-clearance mode instead of 0.30 m): PASS, 3 starts, 0.284--0.291 m clearance. Regressions `push_x60`, `agile` (x4), `walk_drive`, `trot_drive`, `vy_left`: all SUCCESS, within run-to-run spread of the pre-change runs.
- Tuning path, each three jumps: reference only 0.15--0.18 m clearance; jump weights 100 vs 300 identical (revealed the bug); after the fix 0.29 m but a 0.22 m landing dip at the torque limit; touchdownHeight 0.38 softened the landing; clearance 0.31 brought the hip to 28--29 N m planned against 27; torque factor 200 fixed it.
- Math: Section 7.6 of `docs/wheeled_biped_whole_body_inverse_dynamics_mpc.md` (height reference with touchdown and landing heights, $T_f=(v_{to}+\sqrt{v_{to}^2-2g(z_{td}-z_{to})})/g$, takeoff speed with the mid-flight CoM offset, clearance profile $p(u)$, leg height $h_d=z_d-c$ with one fixed-point pass below the CoM-corrected base, jump-only joint term $W_J$ added to Q, barrier factors); the shorter version and the argument table are in `docs/pineapple_jump.md`.
- Implementation: `JumpReference.h` (settings, `footProfile`, flight duration, touchdown/landing segments), `ProceduralMpcMotionManager.cpp` (posture-table checks for the clearance mode, apex posture for the takeoff-speed correction, clearance below the corrected base in the target loop), `WbIdMpcInterface.cpp` (all-joint `jumpJointTrackingCost` and its terminal twin), `parameters.yaml` and `config_builder_utils.hpp` (the four new parameters), `tests/jump_reference_test.cpp` (profile, phase, touchdown and landing checks), `tests/tuning/analyze_pineapple_jump.py` (`foot_jump_checks`).
- Evidence: `docs/pineapple_jump.md` (tables, before/after figure), `docs/assets/pineapple_jump_validation.json`, raw runs in ignored `demo_videos/jump_check/`, video `demo_videos/pineapple_foot_jump/pineapple_foot_jump{,_clean}.mp4` (`tests/pineapple_jump_video.sh render NAME --no-text` for the clean one).
- Still open: joint speeds above the URDF limits (no velocity constraint by the user's choice); the reference is hand-designed, and a jump trajectory optimization like the stand-up's is the next step; flight pitch; perturbation and terrain tests.
- Pushed to main and jazzy: 5109ab9 (code, config, tests), a23dd9f (docs).
- Then pushed in 33f9314: `tests/tuning/render_rviz_replay.py` pre-rolls the half second before the window, because RViz drew its first frame without the link transforms (a white, unposed model at the start of each video part); the jump videos were re-rendered from the same bag with it.

### Jump on a Ramp and With One Tire Raised (2026-11-29)

The user asked for an experiment with videos: the jump with both tires on a ramp, and with one tire on the floor and one on a ramp, with enough height difference between them.

- Terrains (`config/terrains/pineapple/`): `jump_ramp_params.yaml`, a 12-degree slope (x 0.8-2.3 m, to 0.32 m) and a plateau; `jump_split_params.yaml`, a ramp under the left tire only (y 0.07-0.40 m, 0.15 m over 1.5 m, 5.7 degrees) and a plateau. Suite cases `jump_ramp` and `jump_split` (`pineapple_suite.py`, `terrain_jump`): drive along the spawn line at 0.3 m/s from 1 s, stop at 8.9 / 8.8 s (the stand-up leaves the robot at x = -0.38 m; it climbs the 12-degree slope at only 0.21 m/s), jump at stop + 3 s and stop + 8 s.
- Finding 1, before any change: at zero command the MPC creeps down the 12-degree slope at 7.5 cm/s (no slope model, no integral action). The first jump then fired at the foot of the ramp. `wb_id_walk_test.py`: a command entry's fifth element 2 now also holds the point where the entry began (vx = 2 (s_hold - s), clamped to 0.3 m/s, along the line), as an operator would. Controller unchanged.
- Finding 2: the guard refused every jump with the tire grounds more than 0.01 m apart, so `jump_split` (0.095 m) never jumped. Change: `reference.jump.maxGroundHeightDifference` (default 0.01, Pineapple 0.12), and each leg takes the posture row of its own length, $P(h_d-\delta_s)$ with $\delta_s = z^g_s - \frac12(z^g_L+z^g_R)$ frozen at the request (also in the joint-velocity and CoM-offset references). The request is also refused if a leg row would leave the posture table. The `[Jump] start=` line now logs the offsets. Files: `JumpReference.h` (setting), `ProceduralMpcMotionManager.{h,cpp}` (`legPosture`, guard, range check), `parameters.yaml`, `config_builder_utils.hpp`, `config/pineapple/ros2_controllers.yaml`. Math: Section 7.6 "Uneven ground" and its validation boundary.
- Results, four jumps per terrain (two runs), no falls. With one tire raised (0.094-0.102 m; the estimator's offsets match), clearance was 0.242-0.263 m and the base rise 0.103-0.114 m. The floor tire landed 0.02-0.06 s after the raised one, each jump yawed the robot +0.06 to +0.16 rad, speed reached 2.8-3.0 times the limits, and one jump planned the right hip at 1.19 times its limit (applied 0.60). On the 12-degree ramp: clearance 0.204-0.226 m, base rise 0.061-0.077 m, a downhill slide of 0.27-0.43 m and tilt up to 0.22 rad. Flat, same build, 5 runs: clearance 0.282-0.295 m, offsets about 1e-6 m (reference unchanged). In one flat run the calf's planned torque peaked at 1.013 times its limit (applied 0.79), above the 0.82-0.97 of the earlier 8 runs; I count that as run-to-run variance. Table: `docs/pineapple_jump.md`, "Uneven Ground and Ramps".
- Cause of the remaining shortfall, both terrains: the contact model takes each tire's ground as level, so the slope's share of the thrust and landing force (about 0.2 of it on 12 degrees) is not braked. Next step, not started: per-tire ground normals in the contact model (friction cone, rolling constraint, contact point) with a slope estimate, or an external-force estimate. It changes all locomotion, so it was left for the user to decide.
- Video tooling: `CASE=jump_split|jump_ramp tests/pineapple_jump_video.sh record NAME` runs the suite case on its terrain, and `render NAME [--no-text]` as before. The real-time camera frames the drive and the slow motion the first jump. `render_rviz_replay.py --terrain-mjcf` draws the terrain on `/terrain_markers` (half-transparent faces and edge lines: RViz lights from the camera, so top faces seen from the side render black); `config/rviz/pineapple_video.rviz` has the Terrain display. `render_upkie_video.py --terrain-mjcf` / the `terrain_mjcf` label loads the generated module, and the `scene_caption` label names it.
- `analyze_pineapple_jump.py`: tire heights are now taken above each tire's pre-jump height (flat numbers change by under 1 mm); it adds `tire_ground_m` and `horizontal_drift_m`.
- Evidence and videos (ignored): `demo_videos/ramp_jump/` (base, hold, perleg, flat, flat3, video; `run.sh`, `summarize.py`), `demo_videos/pineapple_jump_split/pineapple_jump_split{,_clean}.mp4`, `demo_videos/pineapple_jump_ramp/pineapple_jump_ramp{,_clean}.mp4`.
- Pushed to main and jazzy: 636db70 (code, config), 7e2fba6 (test cases, operator hold, terrain video tooling), then the docs. Section 7.6 now also shows why the per-leg rows put each tire on its own ground, and both parameter tables list `maxGroundHeightDifference`.

### Jump While Moving (2026-11-29)

The user found that the jump could not be commanded while wheel-driving forward or backward, or smoothly while moving with vx, vy, yaw rate or height commands, and asked for it.

- Cause: the guard required rest (|v| <= 0.15 m/s, |w| <= 0.2 rad/s, height within 0.02 m of 0.36 m, `STANCE` now), and the reference held the start pose with zero velocity. In `base_twist` the base cost tracks only velocities, so a jump would have braked the robot to a stop.
- Reference (`ProceduralMpcMotionManager::runJump`, `JumpReference.h`): the jump carries the conditioned forward speed and yaw rate of each solve, clamped to `reference.jump.maxStartSpeed`/`maxStartYawRate` (Pineapple 1.0 m/s, 1.5 rad/s), as the base velocity $(v\cos\psi, v\sin\psi)$ and yaw rate $\omega$ with $\psi$ integrated from the current heading. Solves in flight keep the takeoff values, and no sideways speed is carried. The crouch starts from the base's height and vertical speed 0.1 s after the request ($z_s=h+0.1v_s$, `JumpReference(settings, nominal, start, startSpeed, end)`), and the recovery ends at the commanded height then. The flight is still designed from the nominal 0.36 m. The base height is absolute: the request's mean tire ground plus the jump height.
- Wait: a request waits up to 3 s for the start conditions (upright, pitch/roll rate, sideways speed <= 0.10 m/s, speed and yaw rate within the limits +0.05/+0.10, vertical speed, tire grounds, both tires scheduled down for the next 0.1 s, `base_twist`). Meanwhile `WalkingVelocityTarget::setTwistBound` limits the operator's command before conditioning to (maxStartSpeed, 0, maxStartYawRate), so a vy command's trot winds down through the ordinary ladder and the reference ramps under the rate limits. A first version clamped the filter's output, which stepped a 3.0 rad/s spin to 1.5 within 0.08 s; it was moved before the filter. Past 3 s the request is rejected with the failing condition logged. A press during a jump is still ignored. Moving (above 0.15 m/s or 0.2 rad/s), the tire grounds must be within 0.01 m: the per-leg offsets assume the tires land where they left.
- Hand-off: at the end, `WalkingVelocityTarget::resetFilterTo(v, 0, endHeight, w)` restarts the driving filter there, and it ramps to the stick. Before, it reset the twist to zero and the height to the default.
- Estimator finding (`~/src/state_estimation/legged_robot_state_estimator`, separate repo, branch main): in flight the linear KF kept both tires' tread and height rows, only inflated by `swingNoiseMultiplier` (100). At 0.5 m/s the forward-speed estimate fell from 0.50 to 0.06 m/s over the 0.37 s flight (GT 0.45), and the height read 4 cm low near the apex and 5-7 cm high at touchdown, in the in-place jump too. After touchdown the MPC saw 0.1 m/s against 0.5 m/s: the robot surged to 1.0 m/s and the wheels hit their torque limit. Fix: `wheel.flightPredictOnly` (default false, Pineapple true) skips the correction while no tire is scheduled on the ground. The surge dropped to 0.77 m/s and the wheel torque to 0.80-0.87; the in-place jump is unchanged (clearance 0.290 m, rise 0.126 m). Upkie and the legged robots keep the default. Test `RollingWheelFlightPredictOnlyKeepsTheBallisticState`; estimator README updated.
- Results (shipped config, 26 moving jumps over 13 suite cases, table in `docs/pineapple_jump.md`, "Jumping While Moving"): 0.3/0.5/1.0 m/s, -0.5 m/s, 1.0/1.5 rad/s, 3.0 rad/s (waited 0.16-0.17 s), arc, 0.25 m standing and at 0.5 m/s, 0.28/0.42 m and during a height change, strafing (waited 0.69-0.77 s), mixed, trotting (`gait_switch`, waited 0.40 s). All started, all landed, no fall. Flight speed 0.88-1.00 and yaw rate 0.86-0.98 of the carried values, clearance 0.280-0.309 m, joint speed 2.4-2.7x. Torque within limits except one 5 ms planned sample at a takeoff switch (1.12, applied 0.79) and 16 ms of wheel saturation after one touchdown (backwards while turning). After touchdown the speed swings about +-0.3 m/s, like the in-place jump around zero.
- Over-limit planned torques in the strafing/trotting runs (1.3-1.6) occur at trot steps outside the jump windows; plain `vy_left` without a jump plans 1.32 at the hip too.
- Terrain reruns: split clearance 0.265-0.270 m (was 0.242-0.263), ramp 0.219-0.230 m and slide 0.16-0.18 m (was 0.27-0.43), wheel torque below the limit. Causes: the estimator fix, and the carried 0.08 m/s uphill hold command.
- Regressions: `agile`, `trot_drive`, `push_x60` SUCCESS. Joystick cycle `pineapple_jump_cycle_test.py` 4/5 PASS; the fail is the sit-down "could not reach its balanced crouch" FAULT with GT at 0.303 m, the same signature as 1 of 3 runs before this change. The test now records the estimated base (`PREFIX_estimate.json`) to catch the next one; the cause, probably the estimated height against the check's 1 cm window, is open.
- Tests: `jump_reference_test` (start/end heights and start speed) passes. Note that this workspace builds with `BUILD_TESTING=OFF`, so `colcon build` does not rebuild the test binaries; build them with `cmake -DBUILD_TESTING=ON` in the build dir and the target, then set it back (done here; an earlier "pass" in this session ran a stale binary).
- Analyzer: `analyze_pineapple_jump.py` adds a `motion` block per jump: carried and GT speed and yaw rate before, in flight and after, the speed range, and the start and end heights.
- Lowest height fix (user report: at the lowest commanded height a press sometimes waited until the height changed a little while driving): a first `maxStartHeightOffset` (0.11 m around 0.36 m) ended exactly at the lowest command, 0.25 m, and driving the base sags about 5 mm (0.2448 m measured; `[Jump] Waiting: height`). The window is removed: any start whose jump keeps every leg posture inside the posture table is accepted (the existing check), i.e. the whole command range. `jump_move_low`: three jumps at 0.25 m, standing and at 0.5 m/s, none waited. The log now prints `[Jump] Waiting: <condition>` whenever the waiting condition changes.
- Not done: the TurboMPC port of this change; videos; a sideways jump; moving jumps on uneven ground; the touchdown slip of a freely spinning wheel.
- Evidence (ignored): `demo_videos/move_jump/` (first, flightfix, all, regress, spin, bound, buttons*; `run.sh`, `summarize.py`, `table.py`, `batch3.sh`).
- Pushed to main and jazzy: fe07c73 (code, config, tests), then the docs; the estimator change to `legged_robot_state_estimator` main, 135462e.

## Pineapple Contact Force IMM (2026-12-28)

The user asked for the per-leg contact IMM of Zhou et al. (ICRA 2025, [arXiv 2504.17201](https://arxiv.org/abs/2504.17201)), with swing, stance and collision modes over joint momentum and contact force. It goes in `legged_robot_state_estimator` on a new branch, in the style of the wrench KF IMM of `external_force_estimator`, adapted to Pineapple's two wheel-legs and compared with MuJoCo's contact wrench.

- Branches: `legged_robot_state_estimator` `feat/contact_force_imm` from `main` 77d65b1 (3432dae code, 7bb1727 docs); this repository `feat/contact_force_imm` from `jazzy` a531574 (d044d82 config, b19fa52 test tools, 1925bef docs, then this handoff and the broadcaster rate notes). Merged at the user's request on 2026-12-28 into this repository's `jazzy` and the estimator's `main`, and both feature branches deleted; this repository's `main` does not have it yet.
- What it is: inside `humanoid_linear_kf`, per wheel-leg, three KFs over $z=[p_j; f]$ (leg joint momentum and contact force) and an IMM. Swing has no force state (pinned to zero); stance and collision carry it with $\dot f=-af$. Every mode measures the momentum and the same quasi-static force $\tilde f$ from the joint torques: swing predicts zero, and stance and collision use a small variance inside their cone and a large one outside. Derivation and the differences from the paper: [03_contact_force_imm.md](https://github.com/wei-hsuan-cheng/legged_robot_state_estimator/blob/main/docs/math/03_contact_force_imm.md).
- Adaptations: leg rows of the whole floating-base model at the KF's base estimate (Pineapple's legs are 6.3 of its 11.2 kg); rolling contact at the tire's lowest point, so the wheel row carries $-r f_x$; continuous wheel joints (Pinocchio nq 2) accepted; swing's missing force filled from the target mode in the mixing (Granström, Willett and Bar-Shalom, IEEE TAES 2015), since zero padding pulls the contact modes' force toward zero.
- It drives nothing: the MPC still steps on the gait schedule and the base estimate is unchanged. Its outputs are 37 `contact_force.*` state interfaces of `humanoid_linear_kf`.
- Pineapple config (`contactForce` in [ros2_controllers.yaml](../config/pineapple/ros2_controllers.yaml)): enabled; the MuJoCo joint armature 0.004, damping 0.02 and friction loss 0.1; momentum noise 1e-3 / 1e-4; force variances 900 (swing), 100 (inside a cone) and 1e4 (outside); minimum contact force 20 N. The estimator's defaults stay the paper's Table I.
- Results, gauntlet trot at 0.25 m/s for 45 s on the linear KF without LiDAR, one change per run ([report](results/contact_force_imm.md)): Table I calls a swinging wheel in contact 92 % of its air time. The tuned values (V3) put the contact flag right on 98.3 % of the ticks (gait schedule 96.7 %), see lift-off within 3 ms (p90), keep the median force error in contact under 3 N per axis and the mean NIS at 7.4 of 7.
- Confirmation: the same trot with only `/root/ocs2_ros2_ws` sourced and no overrides reproduced V3 (98.5 % per tick, NIS 7.1).
- Launch as usual (`ros2 launch legged_robot_mpc_controller robot.launch.py robot_name:=pineapple mpc_freq:=200`); the estimator's start-up line ends with `contact force IMM on`. To watch the estimates, spawn `contact_force_broadcaster` ([Contact force estimation](pineapple.md#contact-force-estimation)).
- Ground truth and recording: the wheel contact sensors now report in world axes (`mujoco_contact_frame` world in `pineapple.ros2_control.xacro`; the MPC reads only `normal_force`). `contact_force_broadcaster` (state_interfaces_broadcaster) is declared under `controller_manager`, because the Jazzy spawner has no `--controller-type`, and its interface list is at the end of the file. `tests/wb_id_walk_test.py --record-contact-forces` spawns it at takeover and records every tick with `tests/record_float64_values.py` in a separate process; `--set-estimator KEY=JSON` overrides an estimator parameter, checked against the estimator's parameter file; `tests/contact_force_report.py LABEL=DIR ...` writes the statistics, figures and a PDF.
- Tests and builds: `contact_force_test` 8/8 and `estimator_test` 14/14 in the overlay `/root/src/mpc/cf_imm_ws` (tests on). The estimator is also built in `/root/ocs2_ros2_ws` (tests off); this package needed no rebuild, since its config and xacro are symlinked.
- Raw runs (ignored): `demo_videos/contact_force_imm/` (`run.sh`, `run_variants.sh`, `make_variants.py`, `analyze.py`, `run_ws_confirm.sh`, one directory per run, `contact_force_imm.pdf`).
- Traps: Pinocchio continuous joints are nq 2 (cos, sin); PyYAML reads `1.0e4` as a string, so write `10000.0`; `~/venvs/genesis` has no PyYAML, so generate the variant YAMLs in the container; with `BUILD_TESTING=OFF`, `colcon build` leaves stale test binaries.
- Open: the flag turns on 20-30 ms before MuJoCo's touchdown; P(contact) humps of 0.3-0.5 mid-swing; a mirrored lateral bias of about 4 N (contact point on the tire's mid-plane against MuJoCo's tread width); the collision mode untested (a run into a step riser, e.g. `scene_steps.xml`); the per-tick cost not measured; the noises not yet retuned on hardware; the `contact` and `collision` flags not on the broadcaster topic; no RViz display; nothing consumes the estimate yet.
