/******************************************************************************
Copyright (c) 2025, Manuel Yves Galliker. All rights reserved.
Copyright (c) 2024, 1X Technologies. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#pragma once

#include <atomic>
#include <limits>

#include <ocs2_core/thread_support/BufferedValue.h>
#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/gait/GaitSchedule.h"
#include "legged_robot_mpc_controller/mpc/common/gait/MotionPhaseDefinition.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/StairClimbingPlan.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainFootholdPlanner.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"
#include "legged_robot_mpc_controller/mpc/common/swing_foot_planner/SwingTrajectoryPlanner.h"

namespace ocs2::humanoid {

/**
 * Manages the ModeSchedule and the TargetTrajectories for switched model.
 */
class SwitchedModelReferenceManager : public ReferenceManager {
 public:
  enum class BaseTrackingMode { RelativeTwist, AbsolutePose };

  // Solver-thread-owned window: ballistic flight frees the wheels' vertical swing equalities.
  void setJumpFlightWindow(scalar_t takeoff, scalar_t touchdown,
                          scalar_t start = INFINITY, scalar_t end = INFINITY) {
    jumpTakeoff_ = takeoff; jumpTouchdown_ = touchdown; jumpStart_ = start; jumpEnd_ = end;
  }
  bool isJumpFlight(scalar_t time) const { return time >= jumpTakeoff_ && time < jumpTouchdown_; }
  bool hasJumpCosts(scalar_t time) const { return jumpCosts_.activate && time >= jumpStart_ && time < jumpEnd_; }
  void setJumpCosts(JumpReference::Costs costs) { jumpCosts_ = std::move(costs); }
  const JumpReference::Costs& getJumpCosts() const { return jumpCosts_; }
  /** Whole-body CoM offset from the base and its internal-motion vertical rate, on the solver thread. */
  vector2_t getCenterOfMassOffsetAndRate(const vector_t& state);

  SwitchedModelReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                const PinocchioInterface& pinocchioInterface,
                                const MpcRobotModelBase<scalar_t>& mpcRobotModel);

  ~SwitchedModelReferenceManager() override = default;

  /** Disable copy / move */
  SwitchedModelReferenceManager& operator=(const SwitchedModelReferenceManager&) = delete;
  SwitchedModelReferenceManager(const SwitchedModelReferenceManager&) = delete;
  SwitchedModelReferenceManager& operator=(SwitchedModelReferenceManager&&) = delete;
  SwitchedModelReferenceManager(SwitchedModelReferenceManager&&) = delete;

  /**
   * Capture-point foot placement for flat ground.
   *
   * On flat ground there is no foothold reference at all: the stair plan and the
   * terrain planner are both inactive, getSwingFootholdReference() returns false,
   * and the foot task-space cost has zero position weight. The landing xy is then
   * whatever the optimizer happens to produce. That is fine while the robot is
   * upright, but it leaves nothing to arrest a lateral fall - and lateral walking
   * dynamics are an inverted pendulum whose only real authority IS where the next
   * foot lands. Measured behaviour matches: step width stayed pinned near 0.18 m
   * while roll grew step over step until the robot went over.
   *
   * This closes that loop the standard way. The swing foot is aimed at the
   * capture point (CoM plus CoM velocity over omega), offset laterally by half
   * the nominal step width so the feet stay apart, with the correction clamped so
   * a transient cannot command an unreachable step.
   */
  struct CaptureFootPlacementSettings {
    bool enabled = false;
    scalar_t gain = 0.6;             //!< scales the capture-point correction; 0 reproduces the nominal foothold
    scalar_t stepWidth = 0.18;       //!< nominal lateral spacing between the feet [m]
    scalar_t maxAdjustment = 0.20;   //!< bound on the correction away from nominal [m]
    //! xy foothold tracking weight handed to the foot cost. The dominant knob,
    //! and it wants to be LARGE: on the vx ladder 30 -> 48.5 s, 100 -> 57.5,
    //! 400 -> 65.0, 1600 -> 78.6, 3200 -> 79.2 (saturating). Too weak and the
    //! optimizer simply ignores the foothold.
    scalar_t trackingWeight = 1600.0;
    //! How far ahead to propagate the capture point about the stance foot, in
    //! seconds, capped at the time remaining until touchdown. The DCM diverges as
    //! exp(omega*t), so in principle projecting to touchdown makes the placement
    //! deadbeat. In practice omega ~ 3.7 turns a 0.4 s projection into a 4.5x
    //! amplification that saturates maxAdjustment on every step and destroys the
    //! feedback it was meant to sharpen - measured worse than no projection.
    //! Default 0 is the instantaneous capture point, which measured best; raise
    //! it together with maxAdjustment if you want to explore the deadbeat end.
    scalar_t projectionHorizon = 0.0;
    //! Feedforward step length, as a fraction of (velocity x step period).
    //!
    //! The capture point alone is the DEADBEAT STOPPING placement: put the foot
    //! there and the CoM comes to rest. Steady walking needs the opposite - the
    //! foot must land ahead of the base by about v * T_step / 2 so the body can
    //! keep passing over it. With omega ~ 3.7 the capture term supplies only
    //! 0.27 * v against the ~0.43 * v that a 0.85 s step needs, leaving the robot
    //! a few centimetres short on every step and slowly pitching forward - which
    //! is worse the faster it walks.
    //!
    //! MEASURED NEUTRAL-TO-HARMFUL here, so it defaults to 0: the nominal already
    //! advances by v * timeToTouchdown (see baseAtTouchdown), which covers most of
    //! the same travel, and adding this term on top double-counts it. On the vx
    //! ladder: 0.0 -> 56.3 s, 0.5 -> 56.1 s, 0.8 -> 55.5 s, 1.2 -> 47.1 s. Kept as
    //! a knob because the right split between the two depends on the gait period.
    scalar_t stepLengthGain = 0.0;
    //! Distance from the contact (ankle) frame to the CENTRE of the foot's
    //! support polygon, along the heading direction [m].
    //!
    //! The contact frame is the ankle, but the sole is not centred on it. On the
    //! G1 it spans -0.055 m at the heel to +0.125 m at the toe, so the toe reach
    //! is 2.27x the heel reach. Placing the ankle under the predicted base
    //! therefore leaves 0.125 m of margin for a CoM travelling forward and only
    //! 0.055 m for one travelling backward.
    //!
    //! That asymmetry was the dominant failure mode: with foot placement enabled,
    //! forward walking at 0.05-0.30 m/s never fell across six runs, while every
    //! single fall (4 of 4) happened 1.6-3.8 s into the -0.10 m/s phase.
    //! Subtracting this offset centres the polygon under the base and equalises
    //! the margins at 0.09 m - a 64% gain backward for a reduction forward that
    //! the robot never came close to needing.
    //!
    //! Measured from the model geometry: (0.125 - 0.055) / 2 = 0.035.
    scalar_t footCenterOffset = 0.035;
    //! Raibert neutral point, as a fraction of (velocity x the landing foot's
    //! scheduled stance duration).
    //!
    //! Constant-speed running needs the foot to land as far ahead of the CoM as it
    //! leaves behind, i.e. about v * T_stance / 2 ahead of the base at touchdown;
    //! landing shorter nets propulsion every stance and the robot runs away.
    //! Unlike stepLengthGain this uses the landing foot's own stance time, so it is
    //! well defined for gaits with double support or flight between steps.
    scalar_t stanceTimeGain = 0.0;
    //! Apply the foothold only until this foot's scheduled touchdown. Otherwise the
    //! target also pulls the foot's later swings within the horizon back to it,
    //! which matters once the horizon spans several steps (running).
    bool currentSwingOnly = false;
  };

  /**
   * Use the measured stance-foot height as the swing planner's ground reference,
   * instead of assuming a flat floor at z = 0. Each contact keeps its own ground
   * (measured in contact, held in swing); a swing lands on its partner's ground
   * (contactHeightSequences), and the base-height target follows the mean.
   *
   * adaptToCurrentGroundHeight() computes a ground-height estimate from the
   * stance feet and then, historically, discarded it with `terrainHeight = 0.0`.
   * That constant is what the swing trajectory is built around and what the
   * base-height target is offset by, so it hard-codes a flat floor at the world
   * origin - and it is the single thing that stops this stack walking on sloped
   * or stepped ground however well the state estimator tracks the terrain,
   * because the swing foot is still aimed at z = 0.
   *
   * Off by default: the shipped gains were all tuned against the flat assumption,
   * and on genuinely flat ground the estimate is strictly worse than the constant
   * it replaces. Enable it together with an InEKF height source that does not
   * itself assume a flat plane - "inekf" or "anchored". "kinematic" and "blend"
   * both pin the stance feet to groundZ, which would feed the assumption straight
   * back in and defeat the purpose.
   *
   * @param maxStepPerSolve bounds how far the reference may move in one solver
   *        iteration, so a mis-detected contact cannot demand an impossible swing.
   */
  void setUseTerrainHeightEstimate(bool enabled, scalar_t maxStepPerSolve = 0.01) {
    useTerrainHeightEstimate_ = enabled;
    maxTerrainHeightStep_ = maxStepPerSolve;
  }

  /**
   * Height of a contact frame above the ground it rests on: the wheel radius for rolling wheels, whose contact
   * frames are the wheel centres; zero for feet. The terrain estimate subtracts it.
   */
  void setContactGroundOffset(scalar_t offset) { contactGroundOffset_ = offset; }
  bool usesTerrainHeightEstimate() const { return useTerrainHeightEstimate_; }
  // The ground the last solve's targets were moved to (adaptToCurrentGroundHeight(), rate limited). Solver thread.
  scalar_t getGroundHeightEstimate() const { return previousGroundHeightEstimate_; }

  void setCaptureFootPlacementSettings(const CaptureFootPlacementSettings& settings) {
    captureFootPlacement_ = settings;
  }
  const CaptureFootPlacementSettings& getCaptureFootPlacementSettings() const { return captureFootPlacement_; }

  contact_flag_t getContactFlags(scalar_t time) const;

  bool isInStancePhase(scalar_t time) const { return (getContactFlags(time)[0] && getContactFlags(time)[1]); }

  bool isInContact(scalar_t time, size_t contactIndex) const { return getContactFlags(time)[contactIndex]; };

  /**
   * Swing superimposed on the nominal arm posture while walking.
   *
   * Two separable pieces, kept deliberately apart because only the second one is
   * going to be replaced:
   *
   *  - The NOMINAL arm posture is NOT here. It is the arm block of
   *    `reference.defaultJointState`, which is the posture the arms hold when the
   *    swing evaluates to zero. That is the right home for it - it is the same
   *    posture the terminal cost and the stair planner track - and it is what
   *    decides whether the arms hang at the sides or stick out in front.
   *  - The SWING about that posture is configured here.
   *
   * WHAT THIS IS (phase 1): an open-loop sinusoid locked to the gait phase and
   * scaled by the commanded forward speed. It is a kinematic mimicry of a human
   * arm swing: it does not know what the trunk is actually doing and cannot react
   * to a disturbance. Its only stabilising effect is indirect, through the yaw
   * moment the counter-swinging arms apply against the one the swinging leg
   * generates.
   *
   */
  struct ArmSwingSettings {
    bool enabled = false;
    //! Shoulder-pitch amplitude per unit of commanded forward speed [rad/(m/s)].
    scalar_t shoulderPitchAmplitude = 0.15;
    //! Elbow amplitude per unit of commanded forward speed [rad/(m/s)].
    scalar_t elbowAmplitude = 0.15;
    //! Shifts the swing relative to the gait phase, in fractions of a cycle.
    scalar_t phaseOffset = 0.15;
    //! Hard bound on the offset away from the nominal posture [rad]. Sized from
    //! the collision-free envelope measured on the G1 model: at the shipped
    //! nominal (shoulder roll +-0.20, elbow 1.20) a shoulder-pitch excursion of
    //! +-0.6 rad clears the torso, pelvis and hips with no interpenetration and
scalar_t maxOffset = 0.6;
  };

  void setArmSwingSettings(const ArmSwingSettings& settings) { armSwing_ = settings; }
  const ArmSwingSettings& getArmSwingSettings() const { return armSwing_; }

  void setArmSwingReferenceActive(bool armSwingReferenceActive) { armSwing_.enabled = armSwingReferenceActive; }

  /**
   * Selects how the base tracking cost interprets the target trajectory.
   * RelativeTwist ignores the unobservable world x/y/yaw pose error and tracks
   * horizontal motion in the target heading frame. AbsolutePose retains full
   * world-frame pose tracking for explicit base-pose commands.
   */
  void setBaseTrackingMode(BaseTrackingMode mode) { baseTrackingMode_.setBuffer(mode); }
  BaseTrackingMode getBaseTrackingMode() const { return baseTrackingMode_.get(); }
  bool usesRelativeBaseTwistTracking() const {
    return getBaseTrackingMode() == BaseTrackingMode::RelativeTwist;
  }

  /**
   * External joint-target channel (command_type "joint", mirroring the
   * mpc_controllers reference-manager targets). When a non-empty trajectory is
   * buffered, JointTrackingCost tracks it instead of the internal arm-swing
   * reference; an empty trajectory reverts to the internal reference. States are
   * sized and ordered like the tracked-joint subset. Buffered: setters are
   * thread-safe, consumers read the value swapped in before the solver run.
   */
  void setExternalJointTargets(TargetTrajectories jointTargets) { externalJointTargets_.setBuffer(std::move(jointTargets)); }
  const TargetTrajectories& getExternalJointTargets() const { return externalJointTargets_.get(); }
  bool hasExternalJointTargets() const { return !externalJointTargets_.get().empty(); }

  /**
   * Fixed-sequence stair climbing plan channel. When a plan is set, the swing
   * trajectory planner is fed the plan's per-phase lift-off / touch-down height
   * sequences (instead of flat ground) and the swing-foot cost tracks the
   * planned footholds. Buffered: the setter is thread-safe, consumers read the
   * value swapped in before the solver run. Set nullptr to clear.
   */
  void setStairClimbingPlan(std::shared_ptr<const StairClimbingPlan> plan) { stairClimbingPlan_.setBuffer(std::move(plan)); }
  const std::shared_ptr<const StairClimbingPlan>& getStairClimbingPlan() const { return stairClimbingPlan_.get(); }

  /**
   * Online terrain-aware foothold planning channel (terrain_walk mode).
   * The planner is installed once at configure time; the activation flag is
   * buffered (thread-safe). When active, modifyReferences re-plans the
   * footsteps each cycle from the fetched mode schedule and the desired base
   * trajectory, feeds the resulting height sequences to the swing planner, and
   * terrain-adapts the base height reference.
   */
  void setTerrainFootholdPlanner(std::shared_ptr<TerrainFootholdPlanner> planner) {
    terrainFootholdPlannerPtr_ = std::move(planner);
  }
  void setTerrainWalkActive(bool active) { terrainWalkActive_.setBuffer(active); }
  bool isTerrainWalkActive() const { return terrainWalkActive_.get() && terrainFootholdPlannerPtr_ != nullptr; }
  vector3_t getContactNormal(size_t foot, scalar_t time) const {
    return isTerrainWalkActive() ? terrainFootholdPlannerPtr_->getContactNormal(foot, time) : vector3_t(0.0, 0.0, 1.0);
  }
  /** Sensed terrain for the swing references only (TerrainPerceptionSettings). Thread-safe. */
  void setPerceivedTerrain(std::shared_ptr<const PerceivedTerrain> terrain) { perceivedTerrain_.setBuffer(std::move(terrain)); }
  void setTerrainPerceptionSettings(TerrainPerceptionSettings settings) { terrainPerceptionSettings_ = settings; }
  /** False while the sensed map disagrees with proprioception under the stance tires (consistency). Thread-safe. */
  bool perceivedTerrainTrusted(scalar_t time) const { return time >= distrustUntil_.load(); }
  /** The contact points (wheel centers on wheeled robots) at a state, by forward kinematics. Solver thread. */
  feet_array_t<vector3_t> computeFeetPositions(const vector_t& initState);

  /**
   * Unified swing-foot foothold reference used by the task-space foot cost:
   * dispatches to the fixed stair climbing plan or the online terrain planner.
   * @return true when a foothold reference is active for `foot` at `time`.
   */
  bool getSwingFootholdReference(size_t foot, scalar_t time, vector3_t& positionReference, scalar_t& trackingWeight) const;

  const std::shared_ptr<GaitSchedule>& getGaitSchedule() const { return gaitSchedulePtr_; }

  const std::shared_ptr<SwingTrajectoryPlanner>& getSwingTrajectoryPlanner() const { return swingTrajectoryPtr_; }

  scalar_t getPhaseVariable(scalar_t time) const;

  vector_t getDesiredState(const TargetTrajectories& targetTrajectories, const vector_t& state, scalar_t time) const;

  /**
   * Superimpose the arm swing on the nominal arm posture, in place.
   *
   * @param desiredJointAngles [in/out] the nominal joint reference; only the four
   *        arm entries are modified, each clamped to +-ArmSwingSettings::maxOffset.
   */
  void addArmSwingOffsets(vector_t& desiredJointAngles,
                          const vector_t& xNominal,
                          const vector_t& state,
                          scalar_t time) const;

 protected:
  scalar_t jumpTakeoff_ = std::numeric_limits<scalar_t>::infinity();
  scalar_t jumpTouchdown_ = std::numeric_limits<scalar_t>::infinity();
  scalar_t jumpStart_ = std::numeric_limits<scalar_t>::infinity();
  scalar_t jumpEnd_ = std::numeric_limits<scalar_t>::infinity();
  JumpReference::Costs jumpCosts_;
  virtual void modifyReferences(scalar_t initTime,
                                scalar_t finalTime,
                                const vector_t& initState,
                                size_t initMode,
                                TargetTrajectories& targetTrajectories,
                                ModeSchedule& modeSchedule) override;

  // Adjusts the height of the target trajectories to current terrain height and returns that height.
  scalar_t adaptToCurrentGroundHeight(TargetTrajectories& targetTrajectories, const vector_t& initState, size_t initMode);
  scalar_t previousGroundHeightEstimate_{0.0};
  // Terrain estimate on: the ground under each contact, measured while it is in contact and held in swing.
  feet_array_t<scalar_t> contactGroundHeights_{};
  scalar_t contactGroundOffset_{0.0};
  BufferedValue<std::shared_ptr<const PerceivedTerrain>> perceivedTerrain_{nullptr};
  TerrainPerceptionSettings terrainPerceptionSettings_;
  struct PerceivedSwing {
    scalar_t start{-1e30}, liftOff{0.0}, landing{0.0}, height{-1.0};
    vector2_t foothold{vector2_t::Zero()};
    bool moved{false};
  };
  feet_array_t<PerceivedSwing> perceivedSwings_{};
  scalar_t inconsistentSince_{std::numeric_limits<scalar_t>::quiet_NaN()};
  std::atomic<scalar_t> distrustUntil_{-1e30};
  //! Swings whose touchdown the map moved off a corner: their xy target from lift-off to touchdown.
  struct PerceivedFoothold {
    scalar_t start, end;
    vector3_t position;
  };
  feet_array_t<std::vector<PerceivedFoothold>> perceivedFootholds_{};
  void applyPerceivedTerrain(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                            const ModeSchedule& schedule, TargetTrajectories& targets,
                            feet_array_t<scalar_array_t>& liftOff, feet_array_t<scalar_array_t>& touchDown,
                            scalar_array_t& swingHeights);

  PinocchioInterface pinocchioInterface_;
  const MpcRobotModelBase<scalar_t>* mpcRobotModelPtr_;
  ModeSchedule modeSchedule_;

  ArmSwingSettings armSwing_;

  BufferedValue<TargetTrajectories> externalJointTargets_{TargetTrajectories()};
  BufferedValue<std::shared_ptr<const StairClimbingPlan>> stairClimbingPlan_{nullptr};
  BufferedValue<BaseTrackingMode> baseTrackingMode_{BaseTrackingMode::RelativeTwist};

  // Terrain-aware walking: planner mutated only in modifyReferences (solver
  // thread, pre-solve); read-only during the solve, same pattern as the swing planner.
  std::shared_ptr<TerrainFootholdPlanner> terrainFootholdPlannerPtr_;
  BufferedValue<bool> terrainWalkActive_{false};

  /// Measured feet (contact frame) world positions from FK of the current state.

  /// Recompute the capture-point footholds from the current state. Solver thread
  /// only, called from modifyReferences() before the solve reads them.
  void updateCaptureFootholds(scalar_t initTime, const vector_t& initState);

  bool useTerrainHeightEstimate_ = false;
  scalar_t maxTerrainHeightStep_ = 0.01;

  CaptureFootPlacementSettings captureFootPlacement_;
  feet_array_t<vector3_t> captureFoothold_{vector3_t::Zero(), vector3_t::Zero()};
  feet_array_t<bool> captureFootholdValid_{false, false};
  feet_array_t<scalar_t> captureFootholdTouchdownTime_{0.0, 0.0};

  std::shared_ptr<GaitSchedule> gaitSchedulePtr_;
  std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr_;
};

}  // namespace ocs2::humanoid
