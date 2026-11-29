# Pineapple Vertical Jump

## Design and Sources

The arm-free `pineapple` jump is a one-shot motion, separate from the periodic gait templates and velocity ladder.
The existing `/humanoid/gait_command` value `jump` requests the motion; holding it must not repeat it.
Release the request before requesting another jump.

The shipped jump is a foot-clearance jump: the tires clear about 0.29 m while the base rises only about 0.125 m.
After the crouch the base rises first with the tires still on the ground, and the tires leave near leg extension, from a bent-leg takeoff height.
In flight the legs retract, so the tires keep rising while the base slows near its apex, and peak 0.05--0.06 s after it.
Going down, the base descends first and the legs reach down to meet the ground; the landing then compresses the base about 0.16 m below the standing height to absorb the impact.
The earlier selection raised the base with the tires: a 0.29--0.31 m clearance took a 0.37--0.40 m base rise, about 4.5 times the URDF joint-speed limits, close to 1 kW at the calf and 0.6--1.1 kN touchdown force per wheel.
A high base is not needed to clear the tires; it costs joint speed, power and impact.
Wheel clearance and base rise are set (`footClearance`, `apexRise`) and reported separately: pulling the legs up is not proof of launching the body.
This is a torque-limited MuJoCo result, not a hardware-ready motion: joint speeds still exceed the URDF bounds, 2.3--2.5 times.

[Klemm et al., *Ascento: A Two-Wheeled Jumping Robot*, ICRA 2019, Section IV-B](https://arxiv.org/html/2005.11435v1#S4.SS2) separates leg retraction, triggering, extension, flight and landing.
That supports using an explicit maneuver rather than expecting a periodic foot lift to produce a powerful body jump.
Ascento has a different linkage and elastic mechanism; its achievable height and controller gains do not transfer directly to Pineapple.
[Zhuang et al., *Height Control and Optimal Torque Planning for Jumping With Wheeled-Bipedal Robots*, ICARM 2021](https://doi.org/10.1109/ICARM52023.2021.9536196), has an [author implementation](https://github.com/silvery107/wheeled-bipedal-jumping) using a wheeled-jump dynamics model and torque optimization.
It motivates explicitly measuring actuator feasibility rather than raising a wheel-height target without checking the required body impulse.
No implementation from that AGPL repository is copied here.

## Reference

The jump is a hand-designed kinematic reference that the MPC tracks: quintic crouch and thrust segments, a ballistic flight, and quintic landing and recovery segments.
It is not an offline trajectory optimization, and nothing computes a dynamically feasible trajectory ahead of time.
Only the online MPC (full inverse dynamics, zero flight wrenches, soft actuator bounds) reconciles it with the robot's dynamics, so the reference is a target, not a guarantee.
Pineapple's planned stand-up, in contrast, replays an offline contact-aware trajectory optimization ([Pineapple](pineapple.md)).
The equations are in Section 7.6 of the [WB-ID MPC formulation](wheeled_biped_whole_body_inverse_dynamics_mpc.md#76-one-shot-jump-pineapple).

### Base and CoM

For standing base height $z_0$, base rise $H$ (`apexRise`), takeoff height $z_{\mathrm{to}}$, touchdown height $z_{\mathrm{td}}$ and CoM-to-base offsets $d_{\mathrm{to}}$ (takeoff posture) and $d_{\mathrm{apex}}$ (mid-flight posture), the launch speed and flight duration are

$$
v_{\mathrm{to}} = \sqrt{2g(z_0+H+d_{\mathrm{apex}}-z_{\mathrm{to}}-d_{\mathrm{to}})},\qquad
T_f = \frac{v_{\mathrm{to}}+\sqrt{v_{\mathrm{to}}^2-2g(z_{\mathrm{td}}-z_{\mathrm{to}})}}{g}.
$$

The nominal takeoff-posture trajectory during planned flight is

$$
z_d(s)=z_{\mathrm{to}}+v_{\mathrm{to}}s-\frac12gs^2,\qquad
\dot z_d(s)=v_{\mathrm{to}}-gs.
$$

The full-body CoM, not the base, follows this parabola when the legs move.
If $d(q_j)$ is the CoM height relative to the base, the flight base reference is corrected as

$$
z_{B,d}=z_d+d_{\mathrm{to}}-d(q_{j,d}),\qquad
\dot z_{B,d}=\dot z_d-\dot d(q_{j,d},\dot q_{j,d}).
$$

Pinocchio computes both the offset and its velocity from the complete arm-free robot, rather than approximating the body and wheels as a single lumped mass.
Retracting the legs raises the CoM relative to the base, so the base reference flattens near its apex: the base slows while the tires are still rising.
With the shipped values $v_{\mathrm{to}}\approx2.04$ m/s, $T_f\approx0.37$ s and the touchdown speed is about 1.61 m/s.

### Tires: clearance profile and phase lag

With `footClearance` $C>0$ the tires follow their own clearance profile over the flight,

$$
c(s)=C\,p(s/T_f),\qquad
p(u)=\begin{cases}Q(u;\,\varphi,\ 0,0,0,\ 1,0,0), & u<\varphi\\ Q(u-\varphi;\,1-\varphi,\ 1,0,0,\ 0,0,0), & u\ge\varphi\end{cases}
$$

where $Q$ is the quintic Hermite segment of the crouch and thrust and $\varphi$ is `footPeakPhase`.
The tires leave and meet the ground at rest relative to it (zero clearance velocity and acceleration), and peak at $\varphi T_f$.
The legs retract by the clearance: the posture-table leg height is the corrected base reference minus the clearance, $h_d=z_{B,d}-c$.
The tires peak after the base apex when $\varphi$ exceeds $v_{\mathrm{to}}/(gT_f)$: 0.5 when $z_{\mathrm{td}}=z_{\mathrm{to}}$, 0.56 with the shipped values.
Measured, the base peaks 0.15 s after the planned takeoff and the tires 0.21 s after it.

`touchdownHeight` $z_{\mathrm{td}}$ above $z_{\mathrm{to}}$ makes the legs reach down before touchdown.
The flight then ends earlier and slower (1.61 instead of 2.04 m/s), and the landing has $z_{\mathrm{td}}-z_l$ of travel to brake.
The landing segment runs from $z_{\mathrm{td}}$ at the touchdown velocity and $-g$ to `landingHeight` $z_l$ at rest, then recovers to $z_0$.
The shipped $z_l=0.26$ m is 0.10 m below the standing height.

With `footClearance` 0 the earlier tuck mode applies: the leg height tucks toward `tuckHeight`, touchdown is at $z_{\mathrm{to}}$ and the landing compresses to `crouchHeight`.
The new parameters default to that mode, so a configuration without them is unchanged.
The controller refuses settings whose flight leg height $z_d-c$, landing or touchdown height leaves the posture table.

### Which Argument Sets What

| Parameter | Sets | Shipped |
| --- | --- | --- |
| `apexRise` | base rise above standing (the base's ballistic arc) | 0.10 m (measured 0.123--0.127 m) |
| `footClearance` | peak tire clearance; 0 selects the tuck mode | 0.31 m (measured 0.286--0.291 m) |
| `footPeakPhase` | flight fraction at which the tires peak | 0.6 |
| `crouchHeight`, `takeoffHeight` | crouch depth and the bent-leg takeoff height | 0.20 m, 0.30 m |
| `touchdownHeight` | base height when the tires meet the ground; 0 = `takeoffHeight` | 0.38 m |
| `landingHeight` | landing compression; 0 = `crouchHeight` | 0.26 m |
| `crouchDuration`, `thrustDuration` | | 0.50 s, 0.15 s |
| `landingDuration`, `recoveryDuration` | | 0.30 s, 0.60 s |
| `tuckHeight` | tuck-mode leg height only | unused |
| `maxStartSpeed`, `maxStartYawRate` | largest forward speed and yaw rate a jump starts from and carries ([moving](#jumping-while-moving)) | 1.0 m/s, 1.5 rad/s (defaults 0.15, 0.20) |
| `maxGroundHeightDifference` | largest tire ground height difference a jump starts from; each leg then takes its own posture row ([uneven ground](#uneven-ground-and-ramps)) | 0.12 m (default 0.01) |

These are soft state references, not additional hard height equalities.
The original WB-ID inverse-dynamics equations, zero flight wrenches, motor penalties and simulator actuator limits remain in force.
Dedicated flight disables the ordinary wheel vertical swing equality, so it cannot contradict the ballistic body motion.
The model has no energy-storing leg spring; crouching creates extension travel, and the motors supply the launch energy.

### Why a Structured Reference

The phase difference between the base and the tires is explicit in the reference; the MPC decides how to realize it (contact forces, liftoff timing, torque distribution) within its dynamics and soft bounds.
A one-iteration SQP over a short horizon tracks the nearest reference it is given; it does not discover a jump strategy from a sparse objective such as "tires above 0.3 m".
Costs alone therefore only decide how closely the reference is followed, not what the jump looks like.
A trajectory optimization of the whole jump, offline like the stand-up, would replace the hand-designed shape with a dynamically feasible one; it is future work.

## Jump Joint Weights Now Reach the Legs

`ocs2.costs.jump.jointPositions` is meant to raise the leg posture weights during the jump.
`JointTrackingCost` applies them, but its instance is built with the arm joints only, and arm-free Pineapple has none: the legs only had the ordinary state weight $Q$ (10, 3, 0.1, 0 per leg).
The tuck-mode results below therefore ran without the jump joint weights, and raising them from 100 to 300 in the first foot-clearance trials changed nothing.
`WbIdMpcInterface` now adds a second `JointTrackingCost` over all joints when `costs.jump.activate` is set.
Its gains are zero outside the jump window, so it adds nothing there; inside it they are the jump weights, added to $Q$.
Only Pineapple activates `costs.jump`, so the other robots' problems are unchanged.

## Joint Speed Is the Binding Limit

The user chose not to enforce a hard joint-velocity constraint, because it would change already verified behavior; joint speed is reported instead and kept as low as the soft barriers reach.
With the wheels on the ground during the thrust, the base speed equals the leg extension rate.
The posture table's slope maps the URDF limits (thigh 5.5, calf 6.28 rad/s) to only 0.6--1.36 m/s of base speed, depending on the leg height, against the 2.04 m/s launch.
Within the limits about 0.15 m of tire clearance is reachable; 0.30 m needs at least about 1.5 times the limits.
Taking off from a bent leg helps: near full extension the knee singularity raises the joint speed per unit of base speed.
A jump-window velocity constraint can be added later, scoped like `costs.jump`.

## Validation

All runs use the wheel-aware linear KF in the control loop, flat MuJoCo ground, requested MPC 200 Hz, MRT 1000 Hz and unchanged physical effort bounds.
Simulator ground truth is used only for scoring and kinematic replay, not controller feedback.
`analyze_pineapple_jump.py` scores each jump with `foot_jump_checks`: tire clearance at least 0.28 m, base rise at most 0.15 m, tire apex at least 0.03 s after the base apex, landing dip at least 0.06 m below standing, stable recovery, and planned and applied torques within the effort limits.
Joint speed is reported (`peak_speed_ratio`) without a bar.

| Metric | Foot-clearance jump, shipped (8 runs) | Tuck jump, previous selection (3 runs) |
| --- | --- | --- |
| Checks passed | 8/8 | 0/3 (base rise, phase lag) |
| Lower-tire clearance | 0.286--0.291 m | 0.289--0.313 m |
| Base rise above standing | 0.123--0.127 m | 0.368--0.400 m |
| Whole-body CoM rise | 0.170--0.175 m | 0.347--0.377 m |
| Tire apex after the base apex | 0.05--0.06 s | -0.01--0.00 s |
| Landing dip below standing | 0.155--0.163 m | 0.076--0.090 m |
| Peak sampled touchdown force per wheel | 228--355 N | 642--1096 N |
| Peak joint speed / URDF limit | 2.34--2.53 | 4.44--4.68 |
| Calf, thigh peak speed (limits 6.28, 5.5 rad/s) | 14.7--15.9, 7.4--7.9 rad/s | 27.7--29.4, 13.1--16.5 rad/s |
| Peak calf power | 458--575 W | 887--989 W |
| Peak planned / applied torque / limit | 0.82--0.97 / 0.79--0.93 | 0.94--0.97 / 0.90--0.92 |
| Longest sampled flight | 0.37--0.38 s | 0.46--0.49 s |
| Maximum GT trunk tilt | 0.113--0.137 rad | 0.057--0.064 rad |
| Peak near-term equality SSE | 171--760 | 1.3e4--6.3e4 |
| 95th-percentile MPC advance during the maneuver | 2.7--5.2 ms | 2.4--3.4 ms |

Five runs use the shipped YAML without overrides; three earlier runs set identical values with `--set`.
The tuck jump was re-scored with the same analyzer.
The peak calf power, 458--575 W, is still about twice the 251 W corner of its rated envelope ($40\ \mathrm{N\,m}\times6.28\ \mathrm{rad/s}$); MuJoCo clamps torque, not speed, so passing the effort check does not make the jump feasible on hardware.

The higher tilt is the price of the retraction: the legs swing up and back down within 0.37 s, and the trunk counter-rotates (pitch about -0.09 to +0.11 rad around the flight).
Before the joint-weight fix the legs barely retracted, tilt stayed at 0.05--0.06 rad and the clearance reached only 0.13--0.23 m.
The wheel KF's height estimate spikes 0.12--0.15 m for a few samples at touchdown (tuck jump: 0.07--0.09 m), but stays within 3 cm of ground truth for all but 0.23--0.42 s of the maneuver (tuck jump: 0.60--1.20 s), with a recovery offset of +1 to +2.5 cm (tuck jump: -2.6 to -4.1 cm).

The synthetic-gamepad test stood with Square, made three separate held-Triangle jumps with release and re-press, and sat back to idle with Square.
It recorded exactly three jump starts, 0.284--0.291 m tire clearance (kinematic replay), 0.124--0.129 m base rise and 0.124--0.139 rad maximum tilt.
With the shipped settings, the arm-free regression cases `push_x60`, `agile`, `walk_drive`, `trot_drive` and `vy_left` all succeeded, with minimum MPC rates of 171--185 Hz.
`push_x60` and `trot_drive` match the pre-change regression (peak pitch 0.033 and 0.015 rad against 0.035 and 0.033).
Four `agile` runs gave peak pitch 0.012--0.026 rad and lateral drift +0.14 to +0.29 m, against one pre-change run with 0.017 rad and +0.10 m.
The new term adds exactly zero outside the jump window, and the spread among the four new runs is as large as these differences.

![Before and after: base rise vs tire clearance, joint speed and torque](assets/pineapple_jump_comparison.png)

![Shipped jump: GT height/clearance, contact forces, motor effort/speed and tilt](assets/pineapple_jump_performance.png)

The checked-in [numeric report](assets/pineapple_jump_validation.json) records the shipped settings, every run, the joystick test, the regression summary and the re-scored tuck jump.
Raw artifacts are under `demo_videos/jump_check/` (`final`, `candK1`, `final_buttons`, `final_regression`, `suite_armfree`), and the demo video under `demo_videos/pineapple_foot_jump/`, both git-ignored.

### Tuning Path

Each row is three independent jumps; the reference is the shipped one (`apexRise` 0.10, `takeoffHeight` 0.30, `crouchHeight` 0.20, `thrustDuration` 0.15, `landingHeight` 0.26) unless noted.

| Candidate | Change | Clearance | Base rise | Note |
| --- | --- | --- | --- | --- |
| A | foot-clearance reference, `footClearance` 0.30 | 0.145--0.177 m | 0.147--0.155 m | the plan barely retracted the legs |
| D, D2 | jump joint weights 100, then 300; torque barrier 100 | 0.192--0.200 m | 0.142--0.143 m | no difference: the weights never reached the legs |
| F | joint-weight fix | 0.287--0.291 m | 0.141--0.143 m | landing dip 0.22 m, applied torque at its limit, tilt 0.16--0.18 rad |
| G | `touchdownHeight` 0.38 | 0.262--0.266 m | 0.121--0.123 m | softer landing, tilt 0.09--0.11 rad |
| I1 | thigh and calf weights 300 | 0.277--0.281 m | 0.121--0.123 m | |
| J2 | `footClearance` 0.31 | 0.288--0.290 m | 0.124--0.125 m | planned hip torque 28--29 N m against 27 at takeoff |
| K1 | torque barrier 200 | 0.287--0.291 m | 0.125--0.127 m | 3/3 pass; shipped |

### Previous Tuck-Mode Selection

The tuck mode (`footClearance` 0) shipped first, with `apexRise` 0.36, `crouchHeight` 0.22, `takeoffHeight` 0.40, `tuckHeight` 0.25, `thrustDuration` 0.17 and a 500-times torque barrier.
Before it, the user's periodic 0.50 s stance, 0.25 s flight and `swingHeight: 0.3` template produced only about 35--58 mm base rise with 145--161 mm wheel clearance, which motivated the dedicated maneuver.
A 0.45 m request fell after reaching 0.438 m base rise.
Its artifacts are under `/tmp/codex_pineapple_jump/` in `ros_jazzy`.
To return to it, set `footClearance` to 0 and restore those values.

### Implementation Map

| Part | Code |
| --- | --- |
| Quintic/ballistic phase reference, tire clearance profile, start and end heights | [JumpReference.h](../include/legged_robot_mpc_controller/mpc/common/reference_manager/JumpReference.h) |
| One-shot request, wait and start conditions, per-leg ground offsets, carried speed and yaw rate, contact schedule and CoM-corrected targets | [ProceduralMpcMotionManager.cpp](../src/mpc/common/reference_manager/ProceduralMpcMotionManager.cpp) |
| Driving reference bound while a jump waits, hand-off at its end | [WalkingVelocityTarget.cpp](../src/mpc/common/target/WalkingVelocityTarget.cpp) (`setTwistBound`, `resetFilterTo`) |
| No estimator correction in flight | `legged_robot_state_estimator` (`wheel.flightPredictOnly`), set in [ros2_controllers.yaml](../config/pineapple/ros2_controllers.yaml) |
| Pinocchio CoM offset/rate and jump windows | [SwitchedModelReferenceManager.cpp](../src/mpc/common/reference_manager/SwitchedModelReferenceManager.cpp) |
| Jump-only tracking | [BaseMotionTrackingCost.cpp](../src/mpc/common/cost/BaseMotionTrackingCost.cpp), [JointTrackingCost.cpp](../src/mpc/common/cost/JointTrackingCost.cpp) |
| All-joint jump posture term | [WbIdMpcInterface.cpp](../src/mpc/wb_id/WbIdMpcInterface.cpp) |
| Existing barrier scaled consistently | [TimeScaledPenalty.h](../include/legged_robot_mpc_controller/mpc/common/cost/TimeScaledPenalty.h) |
| Free vertical wheel motion only during dedicated flight | [WbIdWheelContactConstraintCppAd.cpp](../src/mpc/wb_id/constraint/WbIdWheelContactConstraintCppAd.cpp) |
| Reference unit tests | [jump_reference_test.cpp](../tests/jump_reference_test.cpp) |
| Terrain cases, operator hold | [pineapple_suite.py](../tests/tuning/pineapple_suite.py) (`jump_split`, `jump_ramp`), [wb_id_walk_test.py](../tests/wb_id_walk_test.py) (fifth element 2) |
| Moving cases | [pineapple_suite.py](../tests/tuning/pineapple_suite.py) (`moving_jump`, `jump_move_*`) |

No auto-generated constraint expression changes, so changing jump reference/weight parameters does not require regenerating CppAD libraries.

## Uneven Ground and Ramps

Two suite cases drive along the spawn line onto a terrain at 0.3 m/s, stop on it and request two jumps 5 s apart (2026-11-29):

- `jump_split`: a ramp under the left tire only (5.7 degrees, [jump_split_params.yaml](../config/terrains/pineapple/jump_split_params.yaml)), stopped with the left tire about 0.10 m above the right one, which stays on the floor.
- `jump_ramp`: both tires half way up a 12-degree slope ([jump_ramp_params.yaml](../config/terrains/pineapple/jump_ramp_params.yaml)), about 0.15--0.17 m above the floor.

The guard used to refuse any jump whose tire grounds were more than 0.01 m apart.
Now each leg takes the posture-table row of its own length: the leg height above the tires' mean ground, less its own tire's ground offset, frozen at the request.
Both tires therefore leave and meet their own ground together while the trunk stays level ([formulation](wheeled_biped_whole_body_inverse_dynamics_mpc.md#76-one-shot-jump-pineapple), "Uneven ground").
`reference.jump.maxGroundHeightDifference` bounds the request: 0.12 m on Pineapple, the posture table's limit for the shipped heights (the 0.20 m crouch and flight tuck of the higher leg reach the table's 0.14 m end).
On level ground the offsets are about 1e-6 m, and the reference is the symmetric one.

On a slope the MPC creeps downhill at zero command, about 7.5 cm/s on 12 degrees.
It takes the ground under each tire as level: there is no slope model and no integral action.
The cases therefore hold the stop point as an operator would: a `wb_id_walk_test.py` command entry with a fifth element 2 adds a forward speed from the distance along the line.
The controller itself is unchanged for that.

Four jumps per terrain (two runs each), ground truth for scoring only, against the five flat `jump_place` runs of the same build:

| | flat | one tire on a ramp, 0.094--0.102 m higher | both tires on the 12-degree ramp |
| --- | --- | --- | --- |
| Tire clearance, each above its own ground | 0.282--0.295 m | 0.242--0.263 m | 0.204--0.226 m |
| Base rise | 0.121--0.131 m | 0.103--0.114 m | 0.061--0.077 m |
| Tire apex after the base apex | 0.05--0.06 s | 0.05--0.06 s | 0.07--0.08 s |
| Landing dip below the standing height | 0.149--0.168 m | 0.164--0.181 m | 0.202--0.225 m |
| Largest horizontal base excursion | 0.09--0.16 m | 0.10--0.11 m | 0.27--0.43 m, downhill |
| Yaw change over the jump | at most 0.014 rad | +0.06 to +0.16 rad | at most 0.016 rad |
| Liftoff / touchdown spread between the tires | 0.00 / 0.00--0.01 s | 0.00--0.01 / 0.02--0.06 s (the floor tire later) | 0.00--0.01 / 0.00--0.01 s |
| Largest tilt | 0.112--0.147 rad | 0.131--0.190 rad | 0.143--0.223 rad |
| Planned torque peak / limit | 0.82--1.01 | 0.86--1.19 | 0.92--1.00 |
| Joint speed / URDF limit | 2.49--2.57 | 2.80--3.03 | 2.67--2.91 |
| Balance through recovery | 5/5 | 4/4 | 4/4 |

With one tire raised the jump works, but at a cost:
- The higher leg works lower in the posture table, where the joint angles change faster per unit of leg height. Joint speed rises to about 3 times the limits, and the clearance drops by 0.03--0.04 m.
- One of the four jumps planned the right hip at 1.19 and the left calf at 1.11 times their limits (applied 0.60 and 0.79). The torque barrier is soft.
- Each jump turns the robot to the left: the ramp pushes back the raised tire only, and its slope is not modelled.

On the 12-degree ramp the robot lands and recovers every time, but slides 0.27--0.43 m downhill, clears only 0.20--0.23 m and dips deeper.
The thrust's and the landing's contact force tilts with the slope; about a fifth of it pushes downhill, and nothing in the plan brakes the wheels against it.
The applied wheel torque reaches its limit at touchdown in 6 of the 8 terrain jumps (1 of the 5 flat ones).
No terrain jump meets the flat-ground `clearance_ge_0.28` check; all others pass except that torque check in the one split jump.
Videos: `CASE=jump_split tests/pineapple_jump_video.sh record pineapple_jump_split`, then `render` (`--no-text` for the clean one); likewise `jump_ramp`.

Rerun after the moving-start change below (two jumps each): with one tire raised the clearance is 0.265--0.270 m, and on the ramp 0.219--0.230 m with a 0.16--0.18 m slide.
Two things changed: the estimator no longer corrects in flight, and the jump now carries the operator hold's small uphill speed (0.08 m/s), so it no longer stops against the slope.
The applied wheel torque stayed below its limit (0.91--0.99).

## Jumping While Moving

Triangle (or a `jump` request) now works while driving forward or backward, turning, stepping sideways or at any commanded height (2026-11-29).
Before, the guard refused any jump unless the robot stood still at 0.36 m, and the reference held the start pose, braking a moving robot.
The jump now carries the driving command; the equations are in Section 7.6 of the [formulation](wheeled_biped_whole_body_inverse_dynamics_mpc.md#76-one-shot-jump-pineapple) (Trigger, Height reference, State and input reference).

- **Speed and turn.** In `base_twist` the base cost tracks velocity and yaw rate, not position or heading. The jump reference carries the commanded forward speed $v$ and yaw rate $\omega$, bounded by `maxStartSpeed` $\bar v$ (1.0 m/s, the joystick's maximum) and `maxStartYawRate` $\bar\omega$ (1.5 rad/s): $x_d$ has the velocity $(v\cos\psi, v\sin\psi)$ and the yaw rate $\omega$ with $\psi(t)=\psi_i+\omega(t-t_i)$ from the current heading. On the ground it follows the stick; in flight nothing changes the horizontal momentum, so the reference keeps the values at takeoff. No sideways speed: the tires cannot roll sideways.
- **Height.** The crouch starts where the base is 0.1 s after the request, at its vertical speed: $Q(\tau;T_c,z_s,v_s,0,z_c,0,0)$, $z_s=h+0.1v_s$. The recovery ends at the commanded height at the request, $z_e$. The flight is the same at any start: apex, takeoff speed and touchdown are designed from the nominal 0.36 m. Any height works whose jump keeps every leg posture inside the posture table, which is the whole commanded 0.25--0.44 m. A first version also required the height within 0.11 m of 0.36 m, which ended exactly at 0.25 m: driving at the lowest height, where the base sags about 5 mm, a press waited until the height crept back.
- **Waiting.** A request the robot cannot start yet waits up to 3 s. Meanwhile the driving reference is bounded to what a jump can carry, ramping there under the usual command rate limits: no sideways speed (a `vy` command's `trot` winds down to `wheel_drive` through the ordinary gait ladder), and the forward speed and yaw rate within the start limits. The jump starts at the first solve that meets the conditions; after 3 s it is rejected, and the log names the failing one. A press during a jump is still ignored.
- **Hand-off.** At the end the driving command filter restarts at the carried speed and yaw rate and the jump's end height, then ramps to the stick under the usual rate limits (sideways from zero, stepping up to `trot` again).
- **Uneven ground only at rest.** Moving (above 0.15 m/s or 0.2 rad/s) the tires land elsewhere than they took off, so the per-leg ground offsets would be wrong: the tire grounds must then be within 0.01 m.
- **Estimator.** The first runs at 0.5 m/s showed the forward-speed estimate falling from 0.50 to 0.06 m/s over the flight (GT 0.45), and the height estimate off by up to 7 cm. An airborne tire spins freely and is above its ground, and the linear KF kept its tread and height rows, only with inflated noise. After touchdown the MPC saw 0.1 m/s against 0.5 m/s and accelerated: the robot surged to 1.0 m/s with the wheel torque at its limit. `humanoid_linear_kf.wheel.flightPredictOnly` (new, on for Pineapple) skips the correction while no tire is scheduled on the ground. The estimate then follows GT through the flight, the surge drops to 0.77 m/s and the wheel torque to 0.80--0.87. The in-place jump is unchanged within run-to-run spread.

Each case runs the jump requests once on the shipped configuration, ground truth for scoring only. In flight $v$ and $\omega$ are GT medians, against the carried values in brackets. Torque is the peak over each jump's own window, planned / applied as a fraction of the limit:

| Case | Command | Jumps | Waited | $v$ in flight [m/s] | $\omega$ in flight [rad/s] | Clearance [m] | Base rise [m] | Tilt [rad] | Torque | Joint speed / limit |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `jump_place` | rest | 1 | 0 | 0.01 | 0.00 | 0.290 | 0.126 | 0.140 | 0.90 / 0.86 | 2.53 |
| `jump_drive` | 0.3 m/s | 1 | 0 | 0.28 (0.30) | 0.0 | 0.280 | 0.122 | 0.100 | 0.86 / 0.89 | 2.59 |
| `jump_move_05` | 0.5 m/s | 2 | 0 | 0.47--0.48 (0.50) | 0.0 | 0.286--0.292 | 0.125--0.133 | 0.131--0.148 | 0.88 / 0.87 | 2.49--2.50 |
| `jump_move_10` | 1.0 m/s | 2 | 0 | 0.98--1.00 (1.00) | 0.0 | 0.280--0.291 | 0.120--0.129 | 0.109--0.149 | 0.88 / 0.81 | 2.44 |
| `jump_move_back` | -0.5 m/s | 2 | 0 | -0.47 (-0.50) | 0.0 | 0.291--0.303 | 0.128--0.141 | 0.115--0.133 | 0.97 / 0.85 | 2.36--2.56 |
| `jump_turn` | 1.0 rad/s | 1 | 0 | 0.01 | 0.94 (1.00) | 0.286 | 0.123 | 0.103 | 0.85 / 0.80 | 2.64 |
| `jump_move_turn` | 1.5 rad/s | 2 | 0 | 0.00 | 1.43--1.44 (1.50) | 0.290--0.301 | 0.127--0.139 | 0.110--0.138 | 0.88 / 0.84 | 2.46--2.65 |
| `jump_move_arc` | 0.6 m/s, 1.0 rad/s | 2 | 0 | 0.56--0.57 (0.60) | 0.96--0.98 (1.00) | 0.290--0.294 | 0.127--0.139 | 0.139--0.160 | 0.90 / 0.83 | 2.39--2.53 |
| `jump_move_height` | 0.28 m, 0.42 m, 0.42 to 0.30 m | 3 | 0 | 0.00 | 0.00 | 0.285--0.309 | 0.204, 0.083, 0.108 above each start | 0.113--0.186 | 1.12 / 0.83 | 2.42--2.68 |
| `jump_move_low` | 0.25 m (lowest), standing, then 0.5 m/s | 3 | 0 | 0.00, 0.45, 0.44 (0.50) | 0.00 | 0.282--0.303 | 0.231--0.269 above each start | 0.092--0.192 | 0.96 / 0.93 | 2.59--2.67 |
| `jump_move_strafe` | vy 0.2 m/s | 2 | 0.69--0.77 s | -0.01 | 0.00--0.02 | 0.299--0.304 | 0.126 | 0.103--0.122 | 0.92 / 0.82 | 2.72--2.74 |
| `jump_move_mixed` | 0.8 m/s 0.8 rad/s at 0.40 m; -0.6 m/s -1.0 rad/s at 0.30 m; 0.3 m/s with vy 0.15 | 3 | 0, 0, 0.30 s | 0.78, -0.57, 0.28 | 0.70, -0.86, -0.01 | 0.288--0.299 | 0.085--0.199 | 0.118--0.145 | 0.91 / 1.00 | 2.47--2.73 |
| `gait_switch` | trotting at 0.5 m/s | 1 | 0.40 s | 0.48 (0.50) | -0.01 | 0.299 | 0.129 | 0.146 | 0.85 / 0.83 | 2.57 |
| `jump_move_spin` | 3.0 rad/s, above the limit | 2 | 0.16--0.17 s | 0.00 | 1.41--1.44 (1.50) | 0.290--0.306 | 0.127--0.143 | 0.114--0.135 | 0.84 / 0.82 | 2.56--2.65 |

- Every jump started and landed, and the robot kept its balance.
- In flight the robot kept 0.88--1.00 of the carried speed (the least at the lowest height) and 0.86--0.98 of the carried yaw rate. The mixed case's first jump turned at 0.70 rad/s for a 0.80 command because the robot was already turning at only 0.67 before the request (yaw-rate tracking at 0.8 m/s). In its second jump the yaw rate fell from -0.97 to -0.86 rad/s in flight.
- The spin at 3.0 rad/s slows to the 1.5 rad/s limit in 0.16--0.17 s (the yaw acceleration limit), jumps, and spins back up to 2.95 rad/s after.
- Clearance is that of the in-place jump; the start height changes only the base rise above the start.
- The 1.12 planned torque is one 5 ms sample at the takeoff switch of the jump started during the height change, with 0.79 applied; in-place jumps peak at 0.82--0.97 at the same switch.
- The mixed case's 1.00 applied torque is both wheels for 16 ms after the touchdown of the backward turning jump (-0.6 m/s, -1.0 rad/s), with about 0 planned: the wheel servo meeting a wheel that spun freely in the air (touchdown slip, not modelled). The same jump reached 0.85 in an earlier run.
- Strafing and trotting plan up to 1.3--1.6 times the hip and calf torque limits at their steps, before the request and after the jump. Plain strafing without a jump (`vy_left`) does the same (1.32 at the hip), so it belongs to the stepping gait, not the jump.
- In the 0.3 s after touchdown the forward speed swings by about +-0.3 m/s around the command (0.30--0.79 m/s at 0.5 m/s, 0.77--1.29 m/s at 1.0 m/s), as the in-place jump does around zero (-0.16 to +0.30 m/s): the landing's balance recovery.
- Regressions after the change: `agile`, `trot_drive` and `push_x60` succeed, and so do the terrain jumps (above). The joystick cycle passed 4 of 5 runs; one sat-down FAULT ("could not reach its balanced crouch", GT height 0.303 m against the 0.30 m target), as in 1 of 3 runs before the change. That check compares the *estimated* base height with 0.30 m within 1 cm; why the estimate misses it intermittently after jumps is open.
- Torque in the table is the peak over each jump's window, from the request to 0.3 s after the end. The strafing and mixed rows come from a rerun after the wait bound was moved before the command filter (it ramps under the rate limits now; first it switched at once, which turned a 3.0 rad/s spin to 1.5 within 0.08 s).

Run the moving cases with `pineapple_suite.py --cases jump_move_05 jump_move_10 jump_move_back jump_move_turn jump_move_spin jump_move_arc jump_move_height jump_move_low jump_move_strafe jump_move_mixed jump_drive jump_turn gait_switch` (flags as in [Run](#run)); `analyze_pineapple_jump.py` adds a `motion` block per jump (the carried and GT speed and yaw rate before, in flight and after, the speed range, start and end heights).

## Run

Use a clear flat scene and wait for the robot to settle at its nominal 0.36 m height.

```bash
ros2 launch legged_robot_mpc_controller robot.launch.py \
  robot_name:=pineapple mpc_freq:=200 \
  mujoco_model_file:=scene.xml base_command_device:=joystick
```

Use Square with L2 released to stand up, then enable L2 and press Triangle, standing or while driving, turning, strafing or at another height ([Jumping While Moving](#jumping-while-moving)).
Let it land, then release Triangle before requesting another jump; a press during a jump is ignored.
Square can sit down after recovery; do not request sit-down or a target-mode change while airborne.
A press waits up to 3 s for the start conditions (upright, sideways stepping wound down, forward speed within 1.0 m/s, yaw rate within 1.5 rad/s, `base_twist`, and tire grounds within `maxGroundHeightDifference`, 0.12 m, at rest or 0.01 m while moving); meanwhile the driving reference is held within those limits.
The log names the condition a press waits for (`[Jump] Waiting: ...`). A press rejected after the wait is consumed; release and press again.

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
python3 "$S/tests/tuning/pineapple_suite.py" \
  --robot-name pineapple --jobs 1 --domain 202 \
  --out /tmp/pineapple_jump --tag terrain --cases jump_split jump_ramp \
  --record-joints --record-tracking
ROS_DOMAIN_ID=204 python3 "$S/tests/pineapple_jump_cycle_test.py" \
  --prefix /tmp/pineapple_jump_buttons --cycles 3
```

With Python MuJoCo, NumPy and Matplotlib, run `tests/tuning/analyze_pineapple_jump.py PREFIX --plot` to score the GT replay and produce the curves.
Its `foot_jump_pass` is the foot-clearance acceptance above; the older `height_and_landing_pass` (0.30 m base rise) and `accepted` (which also requires the URDF speed limits) belong to the tuck mode and are false for this jump.
The cycle test checks the button logic, balance and a base rise of at least 0.8 `apexRise` in foot-clearance mode; it cannot score tire clearance without MuJoCo.
`tests/pineapple_jump_video.sh record`, then `render` (add `--no-text` for the views only), makes the demo video.

## Next Work

- A trajectory optimization of the whole jump (thrust, flight, landing) with the joint-speed limits, offline like the stand-up, to replace the hand-designed reference.
- A jump-window joint-velocity constraint, scoped like `costs.jump` so ordinary locomotion is unaffected.
- Less flight pitch, for example a symmetric leg swing or a jump-window trunk-pitch weight.
- A slope model: each tire's ground normal in the contact model (friction cone, rolling constraint, contact point), estimated from the tire heights along the path, or an external-force estimate fed to the MPC. It would remove the downhill slide, the turn with one tire on a ramp, and the creep at zero command.
- Perturbation tests, and moving starts on uneven ground (now level only).
- A sideways jump: carrying `vy` would need the thrust to push sideways and the landing to stop the sideways speed with the legs, since the tires cannot roll sideways.
