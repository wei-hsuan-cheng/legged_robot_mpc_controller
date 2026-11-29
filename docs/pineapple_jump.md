# Pineapple Vertical Jump

## Design and Sources

The arm-free `pineapple` jump is a one-shot motion, separate from the periodic gait templates and velocity ladder.
This is a torque-limited MuJoCo checkpoint, not a hardware-ready motion: configured URDF leg-speed bounds are still exceeded.
The existing `/humanoid/gait_command` value `jump` requests the motion; holding it must not repeat it.
Release the request before requesting another jump.
The first acceptance target is a measured 0.30 m base rise on flat ground, with both wheels airborne and a stable landing, using the original motor effort bounds.
Wheel clearance and base rise are reported separately: pulling the legs up is not proof of launching the body.

[Klemm et al., *Ascento: A Two-Wheeled Jumping Robot*, ICRA 2019, Section IV-B](https://arxiv.org/html/2005.11435v1#S4.SS2) separates leg retraction, triggering, extension, flight and landing.
That supports using an explicit maneuver rather than expecting a periodic foot lift to produce a powerful body jump.
Ascento has a different linkage and elastic mechanism; its achievable height and controller gains do not transfer directly to Pineapple.
[Zhuang et al., *Height Control and Optimal Torque Planning for Jumping With Wheeled-Bipedal Robots*, ICARM 2021](https://doi.org/10.1109/ICARM52023.2021.9536196), has an [author implementation](https://github.com/silvery107/wheeled-bipedal-jumping) using a wheeled-jump dynamics model and torque optimization.
It motivates explicitly measuring actuator feasibility rather than raising a wheel-height target without checking the required body impulse.
No implementation from that AGPL repository is copied here.

## Reference

The motion uses smooth crouch and thrust segments, followed by a ballistic CoM reference and smooth landing compression and recovery.
For starting base height $z_0$, desired base rise $H$, takeoff height $z_{\mathrm{to}}$ and CoM-to-base offsets $d_{\mathrm{to}}$ and $d_{\mathrm{tuck}}$, the nominal launch speed and equal-posture flight duration are

$$
v_{\mathrm{to}} = \sqrt{2g(z_0+H+d_{\mathrm{tuck}}-z_{\mathrm{to}}-d_{\mathrm{to}})},\qquad
T_f = \frac{2v_{\mathrm{to}}}{g}.
$$

The nominal takeoff-posture trajectory during planned flight is

$$
z_d(s)=z_{\mathrm{to}}+v_{\mathrm{to}}s-\frac12gs^2,\qquad
\dot z_d(s)=v_{\mathrm{to}}-gs.
$$

The full-body CoM, not the base, follows this parabola when the legs tuck.
If $d(q_j)$ is the CoM height relative to the base and $d_{\mathrm{to}}$ its value in the takeoff posture, the flight base reference is corrected as

$$
z_{B,d}=z_d+d_{\mathrm{to}}-d(q_{j,d}),\qquad
\dot z_{B,d}=\dot z_d-\dot d(q_{j,d},\dot q_{j,d}).
$$

Pinocchio computes both the offset and its velocity from the complete arm-free robot, rather than approximating the body and wheels as a single lumped mass.
This keeps the tuck preference consistent with the flight CoM trajectory; it is still a soft reference and does not replace full inverse dynamics.

These are soft state references, not additional hard height equalities or proof that the requested jump is feasible.
The original WB-ID inverse-dynamics equations, zero flight wrenches, motor penalties and simulator actuator limits remain in force.
Dedicated flight disables the ordinary wheel vertical swing equality, so it cannot contradict the ballistic body motion.
Flight leg retraction is a soft posture-table preference rather than an imposed world-frame wheel curve.
The model has no energy-storing leg spring; crouching creates extension travel, and the motors supply the launch energy.

## Validation

| Milestone | Status |
| --- | --- |
| Reproduce the foot-lift-only baseline | Measured; insufficient body rise |
| Separate a one-shot maneuver from periodic gaits | Implemented; one held request produced one jump |
| Crouch, thrust, CoM-consistent flight and landing references | Built; native derivative checks pass |
| Tune jump-only objective and actuator penalties | Selected 0.36 m request and 500-times jump torque barrier; ordinary locomotion tuning preserved |
| Repeat stable landings and test request/release/retrigger guards | 3/3 independent runs, then 3/3 synthetic-Triangle jumps and Square sit-down |
| Flat driving/trotting and push regressions | 3/3: agile commands, trot-drive, 60 N pushes |
| Test 0.40--0.50 m | The 0.45 m request fell; not an accepted capability |
| Full actuator-envelope and nonlinear-feasibility acceptance | Not passed: URDF speed violations and transient SQP residuals remain |

The pre-change flat-ground baseline used the user's 0.50 s stance, 0.25 s flight and `swingHeight: 0.3` template.
It survived but produced only about 35--58 mm local base rise while estimated wheel clearance reached about 145--161 mm.
This confirms that the large wheel target mainly retracts the legs instead of producing the requested body jump.
Artifact prefix in `ros_jazzy`: `/tmp/codex_pineapple_jump/baseline/jump_place`.
The early candidates below are historical comparisons, not the selected configuration; a configured apex is not a measured result.

The first dedicated run (`/tmp/codex_pineapple_jump/one_shot_v1/jump_place`) survived and settled after a 0.299 m GT base rise, 0.264 m CoM rise, 0.181 m simultaneous tire clearance and about 0.39 s sampled physical flight.
Its estimated tilt stayed below 0.063 rad, with an instrumented MPC worker rate near 190 Hz for the 200 Hz request.
It is not accepted: planned calf torque reached about 48 N m versus the 40 N m limit, hip/wheel commands saturated, and peak calf speed reached about 23.5 rad/s versus the URDF's 6.28 rad/s.
The base remained upright but the legs extended too far during flight; the subsequent trials compare stronger soft posture/vertical-velocity tracking and more conservative actuator penalties.
An altered takeoff-height/timing candidate with stronger experimental tracking reached 0.338 m base rise and 0.354 m wheel clearance, and settled after landing, but reached about 0.309 rad pitch.
Increasing the torque/velocity barrier strengths gave 0.335 m base rise, 0.358 m wheel clearance and 0.235 rad maximum estimated tilt in its first run.
Those tests still exceeded planned effort bounds and URDF leg-speed bounds, so height-only scoring is not full actuator-feasibility acceptance.
The stronger objective and barriers are now scoped to the one-shot jump (`ocs2.costs.jump`); normal locomotion keeps its existing Q/Qf and barriers.
With the full-body CoM correction and jump-only costs, the first corrected run reached 0.372 m base rise and 0.339 m wheel clearance, with 0.067 rad estimated tilt and stable recovery.
Increasing the jump torque barrier to 500 times the baseline kept all sampled planned and applied torques inside their bounds in the first trial: 0.377 m base rise, 0.297 m wheel clearance and 0.063 rad GT tilt.
The selected setting raises the requested base rise from 0.35 to 0.36 m for wheel-clearance margin.
The 0.45 m request with the weaker 100-times torque barrier fell after reaching 0.438 m base rise; it is not accepted or shipped.
All these aggressive candidates still exceed configured URDF joint-speed bounds; simulator effort limits alone do not validate a real motor's torque-speed envelope.

### Selected Results

All runs use the wheel-aware linear KF in the control loop, flat MuJoCo ground, requested MPC 200 Hz, MRT 1000 Hz and unchanged physical effort bounds.
Simulator ground truth is used only for scoring and kinematic replay, not controller feedback.

| Metric | Three independent starts |
| --- | --- |
| Base rise above pre-jump rest | 0.388--0.400 m |
| Simultaneous wheel-bottom clearance | 0.308--0.314 m |
| Longest sampled physical flight | 0.48--0.49 s |
| Maximum GT trunk tilt | 0.059--0.074 rad |
| Stable landing and recovery | 3/3 |
| Peak sampled planned torque / limit | 0.950--0.964 |
| Sampled applied torque within effort limits | All joints, all three runs |
| 95th-percentile MPC advance during maneuver | 2.51--3.09 ms |
| Peak joint speed / configured URDF limit | 4.52--4.97; fails full motor-envelope acceptance |

The synthetic-gamepad test then stood with Square, performed three separate held-Triangle jumps with release/retrigger, and sat back to idle with Square.
It recorded exactly three jump starts, 0.394--0.398 m base rise and maximum GT tilt 0.106--0.149 rad.
The selected profile retains one SQP iteration; measured worker-rate windows across the instrumented runs were about 168--190 Hz for the 200 Hz request.
The 500-times torque factor multiplies the existing relaxed barrier's value and both derivatives only during the jump; the limits themselves are unchanged, and the barrier is still soft.
Transition residuals are not negligible: near-term equality SSE peaked around 1.9e4--2.4e4 and dynamics SSE peaked around 10--289 in these runs.
Successful physical recovery is therefore not a claim of a converged, fully feasible nonlinear policy or hardware safety.
Contact-force and motor peaks are sampled diagnostics, not guaranteed physics-rate extrema.

![Selected flat-ground jump: GT height/clearance, contact forces, motor effort/speed and tilt](assets/pineapple_jump_performance.png)

Raw artifacts are under `/tmp/codex_pineapple_jump/repeat36/`, `/tmp/codex_pineapple_jump/buttons.*` and `/tmp/codex_pineapple_jump/regression/` in `ros_jazzy`.
The checked-in [numeric report](assets/pineapple_jump_validation.json) records the selected settings and each independent trial, including failed speed-envelope acceptance and solver residuals.
The local visual replay is `demo_videos/pineapple_vertical_jump_test.mp4`, intentionally ignored by Git.

### Implementation Map

| Part | Code |
| --- | --- |
| Quintic/ballistic phase reference | [JumpReference.h](../include/legged_robot_mpc_controller/mpc/common/reference_manager/JumpReference.h) |
| One-shot request, guards, contact schedule and CoM-corrected targets | [ProceduralMpcMotionManager.cpp](../src/mpc/common/reference_manager/ProceduralMpcMotionManager.cpp) |
| Pinocchio CoM offset/rate and jump windows | [SwitchedModelReferenceManager.cpp](../src/mpc/common/reference_manager/SwitchedModelReferenceManager.cpp) |
| Jump-only tracking | [BaseMotionTrackingCost.cpp](../src/mpc/common/cost/BaseMotionTrackingCost.cpp), [JointTrackingCost.cpp](../src/mpc/common/cost/JointTrackingCost.cpp) |
| Existing barrier scaled consistently | [TimeScaledPenalty.h](../include/legged_robot_mpc_controller/mpc/common/cost/TimeScaledPenalty.h) |
| Free vertical wheel motion only during dedicated flight | [WbIdWheelContactConstraintCppAd.cpp](../src/mpc/wb_id/constraint/WbIdWheelContactConstraintCppAd.cpp) |

This does not change an auto-generated constraint expression, so changing jump reference/weight parameters does not require regenerating CppAD libraries.

## Run

Use a clear flat scene and wait for the robot to settle at its nominal 0.36 m height.

```bash
ros2 launch legged_robot_mpc_controller robot.launch.py \
  robot_name:=pineapple mpc_freq:=200 \
  mujoco_model_file:=scene.xml base_command_device:=joystick
```

Use Square with L2 released to stand up, then enable L2 with centered sticks and press Triangle.
Keep sticks centered, let it land and settle, then release Triangle before requesting another jump.
Square can sit down after recovery; do not request sit-down or a target-mode change while airborne.
The initial guard rejects moving, tilted, nonnominal-height, unequal-support or non-`base_twist` requests.
The final smoke checks confirmed acceptance at rest and rejection while driving at 0.3 m/s and while holding a 0.28 m base-height command.
A rejected press is consumed; release and press again once ready.

For a separate terminal request, followed by rearming:

```bash
ros2 topic pub --once /humanoid/gait_command std_msgs/msg/String "{data: 'jump'}"
# After landing and recovery:
ros2 topic pub --once /humanoid/gait_command std_msgs/msg/String "{data: ''}"
```

Reproduce the automated jump and button tests from the sourced workspace:

```bash
S=/root/src/mpc/legged_robot_mpc_controller
python3 "$S/tests/tuning/pineapple_suite.py" \
  --robot-name pineapple --jobs 1 --repeat 3 --domain 202 \
  --out /tmp/pineapple_jump --tag check --cases jump_place \
  --record-joints --record-tracking
ROS_DOMAIN_ID=204 python3 "$S/tests/pineapple_jump_cycle_test.py" \
  --prefix /tmp/pineapple_jump_buttons --cycles 3
```

With Python MuJoCo, NumPy and Matplotlib, run `tests/tuning/analyze_pineapple_jump.py PREFIX --plot` to score the GT replay and produce the curves.
Its `height_and_landing_pass`, planned/applied effort checks and URDF speed check are separate; `accepted` requires all of them and is currently false.
Next work is a torque-and-speed-feasible takeoff/landing trajectory with smaller transition defects, then repeated perturbation and terrain tests; increasing `apexRise` alone is not a substitute.
