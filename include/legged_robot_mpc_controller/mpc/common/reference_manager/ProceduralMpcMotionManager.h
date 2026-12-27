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

#include <deque>
#include <optional>

#include <limits>

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>

#include <legged_robot_mpc_controller/mpc/common/command/WalkingVelocityCommand.h>
#include <legged_robot_mpc_controller/mpc/common/command/BasePoseCommand.h>
#include <legged_robot_mpc_controller/mpc/common/gait/GaitSchedule.h>
#include <legged_robot_mpc_controller/mpc/common/gait/ModeSequenceTemplate.h>

#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/command/TargetTrajectoriesCalculatorBase.h"
#include "legged_robot_mpc_controller/mpc/common/target/WalkingVelocityTarget.h"
#include "legged_robot_mpc_controller/mpc/common/target/BasePoseTarget.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/SwitchedModelReferenceManager.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainGaitSupervisor.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainStepPlanner.h"

namespace ocs2::humanoid {

class ProceduralMpcMotionManager : public SolverSynchronizedModule {
 public:
  using VelocityTargetToTargetTrajectories =
      std::function<TargetTrajectories(const vector4_t& velocityTarget, scalar_t initTime, scalar_t finalTime, const vector_t& initState)>;
  using BasePoseTargetToTargetTrajectories =
      std::function<TargetTrajectories(const vector6_t& basePoseTarget, scalar_t initTime, scalar_t finalTime, const vector_t& initState)>;

  enum class TargetMode { BaseTwist, BasePose, StairClimb, TerrainWalk };

  /** One rung of the gait ladder: a gait template and the command band it serves. */
  struct GaitModeStateConfig {
    std::string gaitCommand = "stance";
    scalar_t minLinVelCmd;
    scalar_t maxLinVelCmd;
    //! Band on |vy|; the linear band unless the rung sets lateralVelocity (a wheeled robot rolls along x at any
    //! speed in its rest gait but has to step to move sideways).
    scalar_t minLatVelCmd;
    scalar_t maxLatVelCmd;
    scalar_t minAngVelCmd;
    scalar_t maxAngVelCmd;
    scalar_t linVelErrorThresh;
    scalar_t angVelErrorThresh;
  };

  /**
   * Velocity-based gait selection, from the controller's `ocs2.gait.transitions`
   * parameters (see config/g1/ros2_controllers.yaml for the semantics).
   */
  struct GaitTransitionConfig {
    //! Ordered from slowest to fastest; the first rung is the rest gait (e.g. "stance"). The FSM
    //! moves at most one rung per change.
    std::vector<GaitModeStateConfig> ladder;
    //! Minimum time between two gait changes [s].
    scalar_t minDwellTime = 0.2;
    //! A new gait is spliced in at the first event after initTime + this fraction of
    //! the horizon (GaitScheduleUpdater::updateGaitSchedule).
    scalar_t switchDelayHorizonFraction = 0.7;
  };

  /**
   * Constructor
   *
   * @param [in] gaitMap: The named gait templates (ocs2.gait.templates).
   * @param [in] gaitTransitionConfig: The gait ladder and switching timing (ocs2.gait.transitions).
   * @param [in] referenceFile: The file path containing the default references and velocity limits.
   * @param [in] velocityTargetToTargetTrajectories: A function which transforms the commanded velocities to TargetTrajectories.
   * @param [in] switchedModelReferenceManagerPtr: A pointer to the switched model reference manager used to update gait and references
   */
  ProceduralMpcMotionManager(GaitMap gaitMap,
                             GaitTransitionConfig gaitTransitionConfig,
                             const ReferenceConfig& referenceConfig,
                             std::shared_ptr<SwitchedModelReferenceManager> switchedModelReferenceManagerPtr,
                             const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                             VelocityTargetToTargetTrajectories velocityTargetToTargetTrajectories,
                             BasePoseTargetToTargetTrajectories basePoseTargetToTargetTrajectories);

  ProceduralMpcMotionManager(const ProceduralMpcMotionManager& mpcMotionManager) = delete;

  /**
   * Method called right before the solver runs
   *
   * @param initTime : start time of the MPC horizon
   * @param finalTime : Final time of the MPC horizon
   * @param initState : State at the start of the MPC horizon
   * @param referenceManager : The ReferenceManager which manages both ModeSchedule and TargetTrajectories.
   */
  void preSolverRun(scalar_t initTime,
                    scalar_t finalTime,
                    const vector_t& initState,
                    const ReferenceManagerInterface& referenceManager) override;

  /**
   * Method called right after the solver runs
   *
   * @param primalSolution : primalSolution
   */
  void postSolverRun(const PrimalSolution& primalSolution) override {};

  /// Store the latest bounded walking command; conditioning happens in preSolverRun. Thread-safe.
  void setVelocityCommand(const WalkingVelocityCommand& command);

  /// Reset walking-command filter history on the next solver update. Thread-safe. A finite
  /// initialHeight restarts the height reference there (see WalkingVelocityTarget).
  void requestVelocityTargetFilterReset(scalar_t initialHeight = std::numeric_limits<scalar_t>::quiet_NaN());

  void setBasePoseCommand(const BasePoseCommand& command);

  /// Stores the semantic stair climbing parameters; the plan itself is compiled
  /// and anchored on the solver thread when TargetMode::StairClimb is selected.
  /// Thread-safe.
  void setStairClimbingConfig(StairClimbingConfig config);

  void setTargetMode(TargetMode mode);

  /// Hold a named gait template instead of the velocity-selected ladder rung (e.g. a hop or a
  /// single-support test); an empty name returns to the ladder from stance. Thread-safe; takes
  /// effect at the next solve, spliced in like a ladder change.
  void requestGait(const std::string& gait);
  /** Solver thread: drop an unfinished maneuver when leaving locomotion (sit-down/fall/idle). */
  void cancelJump(scalar_t time);

  TargetMode getTargetMode() const { return targetMode_.load(std::memory_order_acquire); }

  /// Terrain- and balance-driven choice between the gait ladder and a stepping gait (TerrainGaitSupervisor). Set
  /// before the MPC starts; an operator's gait request still overrides it.
  void setTerrainGaitSettings(const TerrainGaitSettings& settings, scalar_t mapTimeout);
  /// The latest sensed terrain for the gait choice. Thread-safe.
  void setPerceivedTerrain(std::shared_ptr<const PerceivedTerrain> terrain);
  /// Terrain-timed steps in the rest gait instead of the stepping gait for the terrain's edges (TerrainStepPlanner);
  /// unknown or misaligned terrain still selects the stepping gait. Set before the MPC starts.
  void setTerrainStepSettings(const TerrainStepSettings& settings);

  static bool transitionToFasterGait(const vector4_t& velCommandVec, const vector6_t& baseVelocity, const GaitModeStateConfig& cfg);

  static bool transitionToSlowerGait(const vector4_t& velCommandVec, const vector6_t& baseVelocity, const GaitModeStateConfig& cfg);

 protected:
  //! The gait ladder, from ocs2.gait.transitions (GaitTransitionConfig::ladder).
  const std::vector<GaitModeStateConfig> gaitModeStates_;
  const scalar_t minGaitDwellTime_;
  const scalar_t gaitSwitchDelayHorizonFraction_;

  size_t currentGaitMode_{0};

  std::shared_ptr<SwitchedModelReferenceManager> switchedModelReferenceManagerPtr_;
  std::shared_ptr<GaitSchedule> gaitSchedulePtr_;
  const MpcRobotModelBase<scalar_t>* mpcRobotModelPtr_;

  std::map<std::string, ModeSequenceTemplate> gaitMap_;

  // Owns the command -> TargetTrajectories path (scale, filter, generate) for both the
  // reference update and the gait selection below.
  WalkingVelocityTarget walkingVelocityTarget_;
  BasePoseTarget basePoseTarget_;
  std::atomic<TargetMode> targetMode_{TargetMode::BaseTwist};

  std::string restGait_{"stance"};  //!< the ladder's first rung
  std::string currentGaitCommand_{"stance"};
  std::string lastGaitCommand_{"stance"};
  scalar_t lastGaitChangeTime_{0.0};

  std::mutex requestedGaitMutex_;
  std::string requestedGait_;        // written by requestGait(), read by the solver thread
  bool requestedGaitActive_{false};  // solver thread only
  bool jumpRequestHeld_{false};
  std::unique_ptr<JumpReference> jump_;
  scalar_t jumpStartTime_{0.0};
  vector_t jumpAnchor_;
  scalar_t jumpGroundOffset_[2]{0.0, 0.0};  // left, right tire ground above their mean at the request [m]
  scalar_t jumpSupportHeight_{0.0};         // the tires' mean ground at the request [m]
  // A request waits up to jumpWaitTime_ for the start conditions; meanwhile the driving reference is bounded.
  bool jumpPending_{false};
  scalar_t jumpPendingSince_{0.0};
  std::string jumpWaitReason_;  // the condition the waiting request last failed, logged when it changes
  static constexpr scalar_t jumpWaitTime_ = 3.0;
  // [forward speed, yaw rate] the jump carries; held from takeoff to touchdown.
  vector2_t jumpTwist_{vector2_t::Zero()};
  void endJumpWait();
  /** command: the conditioned [v_x, v_y, height, yaw_rate] of this solve. */
  bool runJump(const std::string& request, scalar_t initTime, scalar_t finalTime, const vector_t& initState,
               const vector4_t& command);

  // Stair climbing: semantic config is shared with the ROS thread; the compiled
  // plan is owned by the solver thread (created / cleared in preSolverRun).
  const ReferenceConfig referenceConfig_;
  std::mutex stairClimbingConfigMutex_;
  std::shared_ptr<const StairClimbingConfig> stairClimbingConfig_;
  std::shared_ptr<const StairClimbingPlan> activeStairClimbingPlan_;
  bool stairClimbFinishedLogged_{false};

  /// Handles TargetMode::StairClimb inside preSolverRun (solver thread).
  void runStairClimbing(scalar_t initTime, const vector_t& initState);

  // Terrain gait: the supervisor and its state are the solver thread's; the map comes from the ROS thread.
  std::unique_ptr<TerrainGaitSupervisor> terrainGait_;
  scalar_t terrainMapTimeout_{0.5};
  std::mutex perceivedTerrainMutex_;
  std::shared_ptr<const PerceivedTerrain> perceivedTerrain_;
  bool terrainGaitActive_{false};
  TerrainGaitSupervisor::Reason terrainGaitReason_{TerrainGaitSupervisor::Reason::None};
  /** Solver thread: whether the supervisor holds the stepping gait for this solve (logs its changes). */
  bool updateTerrainGait(scalar_t initTime, const vector_t& initState, const vector4_t& command);

  // Terrain-timed steps: solver thread only. plannedSteps_ are the steps put in the schedule (latched or pending).
  std::unique_ptr<TerrainStepPlanner> stepPlanner_;
  bool crowdedEdges_{false};  // the last crowded() result, for the log
  bool loggedTerrainStepping_{false};  // the supervisor's last logged decision
  std::string loggedBlockReason_;
  scalar_t loggedBlockTime_{-1e30};
  scalar_t loggedRelaxTime_{-1e30};
  std::vector<TerrainStepPlanner::Step> plannedSteps_;
  std::array<std::optional<TerrainStepPlanner::Step>, 2> landedSteps_;  // each tire's last landed planned step
  std::deque<std::pair<scalar_t, std::array<Eigen::Vector2d, 2>>> tireHistory_;  // contact points, last 2 s
  //! The last step plan for display (odometry frame), written by runStepPlanner(). Solver thread only.
  struct StepPlanDisplay {
    scalar_t time{-1e30};
    Eigen::Vector2d direction{1.0, 0.0};
    std::array<Eigen::Vector2d, 2> tires{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};  // contact points
    std::array<scalar_t, 2> grounds{0.0, 0.0};  // the ground under each tire (the MPC's)
    std::vector<TerrainStepPlanner::Step> steps;
    std::array<std::vector<TerrainStepPlanner::Region>, 2> regions;
  };
  StepPlanDisplay stepPlanDisplay_;
  /** Solver thread: whether the map lets this solve plan terrain-timed steps. */
  bool stepPlanningAllowed(scalar_t initTime);
  std::array<scalar_t, 2> loggedLiftOff_{-1e30, -1e30};
  /** Solver thread, in the rest gait: replans the steps not yet latched (none unless allowed) and splices them into
   * the schedule. */
  TerrainStepPlanner::Input stepPlannerInput(scalar_t initTime, const vector_t& initState,
                                             const vector4_t& command);
  void runStepPlanner(scalar_t initTime, scalar_t finalTime, const vector_t& initState, const vector4_t& command,
                      bool allowed);
};

}  // namespace ocs2::humanoid
