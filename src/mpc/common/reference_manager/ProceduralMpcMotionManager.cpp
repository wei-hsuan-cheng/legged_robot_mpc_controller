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

#include "legged_robot_mpc_controller/mpc/common/reference_manager/ProceduralMpcMotionManager.h"


#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include "legged_robot_mpc_controller/mpc/common/gait/GaitScheduleUpdater.h"
#include "legged_robot_mpc_controller/mpc/common/gait/ModeSequenceTemplate.h"

namespace ocs2::humanoid {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
ProceduralMpcMotionManager::ProceduralMpcMotionManager(GaitMap gaitMap,
                                                       GaitTransitionConfig gaitTransitionConfig,
                                                       const ReferenceConfig& referenceConfig,
                                                       std::shared_ptr<SwitchedModelReferenceManager> switchedModelReferenceManagerPtr,
                                                       const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                                                       VelocityTargetToTargetTrajectories velocityTargetToTargetTrajectories,
                                                       BasePoseTargetToTargetTrajectories basePoseTargetToTargetTrajectories)
    : gaitModeStates_(std::move(gaitTransitionConfig.ladder)),
      minGaitDwellTime_(gaitTransitionConfig.minDwellTime),
      gaitSwitchDelayHorizonFraction_(gaitTransitionConfig.switchDelayHorizonFraction),
      switchedModelReferenceManagerPtr_(switchedModelReferenceManagerPtr),
      gaitSchedulePtr_(switchedModelReferenceManagerPtr_->getGaitSchedule()),
      mpcRobotModelPtr_(&mpcRobotModel),
      gaitMap_(std::move(gaitMap)),
      walkingVelocityTarget_(referenceConfig, std::move(velocityTargetToTargetTrajectories)),
      basePoseTarget_(referenceConfig, mpcRobotModel, std::move(basePoseTargetToTargetTrajectories)),
      referenceConfig_(referenceConfig) {
  // preSolverRun() indexes the ladder and falls back to rung 0, the rest gait ("stance" on the legged robots,
  // "wheel_drive" on Upkie); the loader validates the file, this guards direct construction.
  if (gaitModeStates_.empty()) {
    throw std::invalid_argument("[ProceduralMpcMotionManager] the gait ladder is empty");
  }
  restGait_ = gaitModeStates_.front().gaitCommand;
  currentGaitCommand_ = lastGaitCommand_ = restGait_;
  for (const auto& rung : gaitModeStates_) {
    if (gaitMap_.count(rung.gaitCommand) == 0) {
      throw std::invalid_argument("[ProceduralMpcMotionManager] gait ladder names '" + rung.gaitCommand +
                                  "', which the gait library does not define");
    }
  }
  if (referenceConfig_.jump.activate) {
    JumpReference check(referenceConfig_.jump, referenceConfig_.defaultBaseHeight);
    if (referenceConfig_.postureHeights.empty() ||
        referenceConfig_.jump.crouchHeight < referenceConfig_.postureHeights.front() ||
        referenceConfig_.jump.takeoffHeight > referenceConfig_.postureHeights.back() ||
        referenceConfig_.jump.tuckHeight < referenceConfig_.postureHeights.front() ||
        referenceConfig_.jump.tuckHeight > referenceConfig_.postureHeights.back()) {
      throw std::invalid_argument("jump crouch/takeoff/tuck must be covered by the posture table");
    }
    if (referenceConfig_.jump.footClearance > 0.0) {
      // Foot-clearance mode: the legs retract to (base height - tire clearance), which must stay inside the table.
      const double low = referenceConfig_.postureHeights.front();
      const double high = referenceConfig_.postureHeights.back();
      if (check.landingHeight() < low || check.landingHeight() > high || check.touchdownHeight() > high) {
        throw std::invalid_argument("jump landingHeight/touchdownHeight must be covered by the posture table");
      }
      for (double f = 0.0; f <= check.flightDuration; f += 0.005) {
        if (check.sample(check.takeoffTime() + f).legHeight < low - 1e-9) {
          throw std::invalid_argument("jump footClearance needs a leg height below the posture table at " +
                                      std::to_string(f) + " s into the flight: lower it or raise apexRise/takeoffHeight");
        }
      }
    }
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::setStairClimbingConfig(StairClimbingConfig config) {
  std::lock_guard<std::mutex> lock(stairClimbingConfigMutex_);
  stairClimbingConfig_ = std::make_shared<const StairClimbingConfig>(std::move(config));
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::setVelocityCommand(const WalkingVelocityCommand& command) {
  walkingVelocityTarget_.setCommand(command);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::requestGait(const std::string& gait) {
  std::lock_guard<std::mutex> lock(requestedGaitMutex_);
  requestedGait_ = gait;
}

void ProceduralMpcMotionManager::cancelJump(scalar_t time) {
  jumpRequestHeld_ = false;
  endJumpWait();
  if (!jump_) { return; }
  jump_.reset();
  switchedModelReferenceManagerPtr_->setJumpFlightWindow(INFINITY, INFINITY);
  gaitSchedulePtr_->insertModeSequenceTemplate(gaitMap_.at(restGait_), time, time + 0.5);
  currentGaitMode_ = 0;
  currentGaitCommand_ = lastGaitCommand_ = restGait_;
}

void ProceduralMpcMotionManager::endJumpWait() {
  jumpPending_ = false;
  walkingVelocityTarget_.setTwistBound(vector3_t::Constant(std::numeric_limits<scalar_t>::infinity()));
}

void ProceduralMpcMotionManager::requestVelocityTargetFilterReset(scalar_t initialHeight) {
  walkingVelocityTarget_.requestFilterReset(initialHeight);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::setBasePoseCommand(const BasePoseCommand& command) {
  basePoseTarget_.setCommand(command);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::setTargetMode(TargetMode mode) {
  const TargetMode previousMode = targetMode_.load(std::memory_order_acquire);
  if (mode != previousMode) {
    walkingVelocityTarget_.requestFilterReset();
  }
  if (mode == TargetMode::BasePose && previousMode != TargetMode::BasePose) {
    basePoseTarget_.requestCurrentPoseLatch();
  }
  targetMode_.store(mode, std::memory_order_release);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

bool ProceduralMpcMotionManager::transitionToFasterGait(const vector4_t& velCommandVec,
                                                        const vector6_t& baseVelocity,
                                                        const GaitModeStateConfig& cfg) {
  // Include the speed boundary despite roundoff in the recursive command filter.
  constexpr scalar_t speedBoundaryTolerance = 1e-9;
  bool fasterGaitRequested = (std::abs(velCommandVec(0)) >= cfg.maxLinVelCmd - speedBoundaryTolerance ||
                              std::abs(velCommandVec(1)) >= cfg.maxLatVelCmd - speedBoundaryTolerance ||
                              std::abs(velCommandVec(3)) > cfg.maxAngVelCmd);

  bool withinMaxSpeedErrorThreshold = (std::abs(baseVelocity(0)) > cfg.maxLinVelCmd - cfg.linVelErrorThresh ||
                                       std::abs(baseVelocity(1)) > cfg.maxLatVelCmd - cfg.linVelErrorThresh ||
                                       std::abs(baseVelocity(3)) > cfg.maxAngVelCmd - cfg.angVelErrorThresh);
  return fasterGaitRequested && withinMaxSpeedErrorThreshold;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

bool ProceduralMpcMotionManager::transitionToSlowerGait(const vector4_t& velCommandVec,
                                                        const vector6_t& baseVelocity,
                                                        const GaitModeStateConfig& cfg) {
  bool slowerGaitRequested = (std::abs(velCommandVec(0)) < cfg.minLinVelCmd && std::abs(velCommandVec(1)) < cfg.minLatVelCmd &&
                              std::abs(velCommandVec(3)) < cfg.minAngVelCmd);

  // NOTE the third term reads baseVelocity, not velCommandVec.
  //
  // It used to read `velCommandVec(3)`, which is the COMMAND - and the command
  // is what `slowerGaitRequested` above has already established is near zero.
  // The yaw term of this check was therefore trivially true whenever the
  // operator stopped commanding, so the guard degenerated to "vx and vy are
  // small" and the FSM would drop into stance while the base was still turning.
  // The sibling transitionToFasterGait() uses baseVelocity for all three, and
  // the variable is named baseSpeedSlowEnough, so this was a copy-paste slip.
  //
  // Why it matters: stance cannot take a recovery step. Committing to it while
  // the robot still carries momentum leaves a residual lean that nothing can
  // correct, and it grows until the robot falls - which is exactly the
  // "leans over and falls a moment after I stop walking" failure.
  bool baseSpeedSlowEnough = (std::abs(baseVelocity(0)) < cfg.minLinVelCmd + cfg.linVelErrorThresh &&
                              std::abs(baseVelocity(1)) < cfg.minLatVelCmd + cfg.linVelErrorThresh &&
                              std::abs(baseVelocity(3)) < cfg.minAngVelCmd + cfg.angVelErrorThresh);

  return slowerGaitRequested && baseSpeedSlowEnough;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::preSolverRun(scalar_t initTime,
                                              scalar_t finalTime,
                                              const vector_t& initState,
                                              const ReferenceManagerInterface& referenceManager) {
  const TargetMode targetMode = getTargetMode();
  if (targetMode != TargetMode::BaseTwist && jump_) { cancelJump(initTime); }
  switchedModelReferenceManagerPtr_->setBaseTrackingMode(
      targetMode == TargetMode::BasePose ? SwitchedModelReferenceManager::BaseTrackingMode::AbsolutePose
                                         : SwitchedModelReferenceManager::BaseTrackingMode::RelativeTwist);

  if (targetMode == TargetMode::StairClimb) {
    switchedModelReferenceManagerPtr_->setTerrainWalkActive(false);
    runStairClimbing(initTime, initState);
    return;
  }
  // Terrain-aware walking rides the velocity-command path below; the online
  // foothold planner in the reference manager does the terrain adaptation.
  switchedModelReferenceManagerPtr_->setTerrainWalkActive(targetMode == TargetMode::TerrainWalk);
  if (activeStairClimbingPlan_) {
    // Left stair climbing mode: drop the plan so the swing planner reverts to
    // flat ground and the gait FSM takes over again from stance.
    activeStairClimbingPlan_.reset();
    switchedModelReferenceManagerPtr_->setStairClimbingPlan(nullptr);
    stairClimbFinishedLogged_ = false;
    currentGaitMode_ = 0;
    currentGaitCommand_ = lastGaitCommand_ = restGait_;
    std::cout << "[ProceduralMpcMotionManager] Stair climbing plan cleared." << std::endl;
  }

  vector4_t filteredVelCommand;
  if (targetMode == TargetMode::BasePose) {
    BasePoseTarget::Output target = basePoseTarget_.evaluate(initTime, finalTime, initState);
    switchedModelReferenceManagerPtr_->setTargetTrajectories(std::move(target.targetTrajectories));
    filteredVelCommand = target.motionCommand;
  } else {
    WalkingVelocityTarget::Output target = walkingVelocityTarget_.evaluate(initTime, finalTime, initState);
    // The commanded height is above the ground under the tires. These targets are new at every solve, so they start
    // on that ground; the reference manager moves them only by its change since (adaptToCurrentGroundHeight()).
    // Without this, the base kept its odom height up a staircase: 12 cm low on the first stair, 25 cm on the second.
    if (targetMode == TargetMode::BaseTwist && switchedModelReferenceManagerPtr_->usesTerrainHeightEstimate()) {
      const scalar_t ground = switchedModelReferenceManagerPtr_->getGroundHeightEstimate();
      for (auto& state : target.targetTrajectories.stateTrajectory) {
        mpcRobotModelPtr_->adaptBasePoseHeight(state, ground);
      }
    }
    switchedModelReferenceManagerPtr_->setTargetTrajectories(std::move(target.targetTrajectories));
    filteredVelCommand = target.conditionedCommand;
  }

  // Derived from currentGaitMode_ on every call, NOT cached.
  //
  // This was a function-local `static`, which made it a single value shared
  // across every instance and every activation, initialised once on the first
  // call ever and thereafter updated only inside the two transition branches
  // below. It desynchronised from currentGaitMode_ in normal operation: the
  // stair-climbing exit path above and the TerrainWalk branch below both assign
  // `currentGaitMode_ = 0` without touching it, so the FSM would go on testing
  // the speed thresholds of a mode it was no longer in, and the next
  // `currentGaitMode_++` would step from 0 while the thresholds came from some
  // other mode. Being `static`, it also carried the previous run's gait state
  // into a fresh activation.
  //
  // currentCfg IS BY DEFINITION the config of the current mode, so deriving it
  // makes the desynchronisation unrepresentable rather than merely fixed.
  const GaitModeStateConfig& currentCfg = gaitModeStates_[currentGaitMode_];
  vector6_t baseVelocity = mpcRobotModelPtr_->getBaseComVelocity(initState);

  std::string requestedGait;
  {
    std::lock_guard<std::mutex> lock(requestedGaitMutex_);
    requestedGait = requestedGait_;
  }
  if (referenceConfig_.jump.activate) {
    if (runJump(requestedGait, initTime, finalTime, initState, filteredVelCommand)) { return; }
    if (requestedGait == "jump") { requestedGait.clear(); }
  }
  if (!requestedGait.empty() && gaitMap_.count(requestedGait) == 0) {
    std::cerr << "[ProceduralMpcMotionManager] requested gait '" << requestedGait << "' is not a template; ignored." << std::endl;
    requestedGait.clear();
  }

  const bool terrainStepping = targetMode == TargetMode::BaseTwist && updateTerrainGait(initTime, initState,
                                                                                         filteredVelCommand);
  // Terrain-timed steps in the rest gait replace the stepping gait for the map's edges; unknown terrain, a map that
  // slid with the odometry or edges too close to roll between still select the stepping gait.
  const bool crowded = stepPlanner_ && targetMode == TargetMode::BaseTwist &&
                       stepPlanner_->crowded(stepPlannerInput(initTime, initState, filteredVelCommand));
  if (stepPlanner_ && crowded != crowdedEdges_) {
    crowdedEdges_ = crowded;
    std::cout << "[TerrainStep] t=" << initTime
              << (crowded ? " crowded edges: stepping gait" : " edges apart: planned steps") << std::endl;
  }
  const bool planSteps = stepPlanner_ && targetMode == TargetMode::BaseTwist && stepPlanningAllowed(initTime) &&
                         (!terrainStepping || terrainGaitReason_ == TerrainGaitSupervisor::Reason::Edge) && !crowded;
  if (!requestedGait.empty()) {
    // An explicitly requested template overrides the velocity ladder while it is set.
    currentGaitMode_ = 0;
    currentGaitCommand_ = requestedGait;
    requestedGaitActive_ = true;
  } else if (requestedGaitActive_) {
    // Released: back to the ladder from its first rung.
    requestedGaitActive_ = false;
    currentGaitMode_ = 0;
    currentGaitCommand_ = gaitModeStates_[0].gaitCommand;
    lastGaitChangeTime_ = initTime;
  } else if (terrainStepping && !planSteps) {
    // The terrain or the robot's balance asks for steps; the ladder resumes from its first rung afterwards.
    terrainGaitActive_ = true;
    currentGaitMode_ = 0;
    currentGaitCommand_ = terrainGait_->settings().steppingGait;
  } else if (terrainGaitActive_) {
    terrainGaitActive_ = false;
    currentGaitMode_ = 0;
    currentGaitCommand_ = gaitModeStates_[0].gaitCommand;
    lastGaitChangeTime_ = initTime;
  } else if (targetMode == TargetMode::TerrainWalk) {
    // Terrain-aware walking uses a fixed, deliberately slow gait with generous
    // double support (the "terrain_walk" template in ocs2.gait, matching the
    // stair-climb swing/stance timing) instead of the velocity-based gait FSM,
    // which would speed up and shorten the double support and fall on stairs.
    const std::string terrainGait = (gaitMap_.count("terrain_walk") > 0) ? "terrain_walk" : "slow_walk";
    const bool moving = std::abs(filteredVelCommand(0)) > 0.03 || std::abs(filteredVelCommand(1)) > 0.03 ||
                        std::abs(filteredVelCommand(3)) > 0.05;
    currentGaitMode_ = 0;
    currentGaitCommand_ = moving ? terrainGait : restGait_;
  } else if (initTime > lastGaitChangeTime_ + minGaitDwellTime_) {  // do not change the gait pattern too often
    // The bounds are enforced explicitly rather than left to the sentinel
    // thresholds in gaitModeStates_ ("stance" has minLinVelCmd = -0.1, which no
    // absolute value can go below; "run" has maxLinVelCmd = 10.0, which none
    // reaches). Those do hold today, but they are the only thing standing
    // between this and a size_t underflow at mode 0 or an out-of-bounds read at
    // the last mode, and they are easy to invalidate by editing a threshold.
    if (currentGaitMode_ + 1 < gaitModeStates_.size() &&
        transitionToFasterGait(filteredVelCommand, baseVelocity, currentCfg)) {
      std::cout << "filteredVelCommand: " << filteredVelCommand.transpose() << std::endl;
      std::cout << "Linear limits: " << currentCfg.minLinVelCmd << ", " << currentCfg.maxLinVelCmd << std::endl;
      currentGaitMode_++;
      currentGaitCommand_ = gaitModeStates_[currentGaitMode_].gaitCommand;
      std::cout << "ProceduralMpcMotionManager: Increasing to gait:" << currentGaitCommand_ << std::endl;
      lastGaitChangeTime_ = initTime;
    } else if (currentGaitMode_ > 0 &&
               transitionToSlowerGait(filteredVelCommand, baseVelocity, currentCfg)) {
      std::cout << "filteredVelCommand: " << filteredVelCommand.transpose() << std::endl;
      std::cout << "Linear limits: " << currentCfg.minLinVelCmd << ", " << currentCfg.maxLinVelCmd << std::endl;
      currentGaitMode_--;
      currentGaitCommand_ = gaitModeStates_[currentGaitMode_].gaitCommand;
      std::cout << "ProceduralMpcMotionManager: Decreasing to gait:" << currentGaitCommand_ << std::endl;
      lastGaitChangeTime_ = initTime;
    }
  }

  if (currentGaitCommand_ != lastGaitCommand_) {
    ModeSequenceTemplate modeSequenceTemplate = gaitMap_.at(currentGaitCommand_);

    GaitScheduleUpdater::updateGaitSchedule(gaitSchedulePtr_, modeSequenceTemplate, initTime, finalTime,
                                            gaitSwitchDelayHorizonFraction_);
    lastGaitCommand_ = currentGaitCommand_;
  }
  if (stepPlanner_ && targetMode == TargetMode::BaseTwist && !requestedGaitActive_ && !terrainGaitActive_ &&
      currentGaitCommand_ == restGait_) {
    runStepPlanner(initTime, finalTime, initState, filteredVelCommand, planSteps);
  } else if (stepPlanner_) {
    // treads only from a plan; another gait's swings cross terrain the planner did not look at
    switchedModelReferenceManagerPtr_->setFootholdRegions({}, vector2_t::UnitX());
    landedSteps_ = {};
    tireHistory_.clear();
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void ProceduralMpcMotionManager::setTerrainGaitSettings(const TerrainGaitSettings& settings, scalar_t mapTimeout) {
  if (!settings.enabled) {
    terrainGait_.reset();
    return;
  }
  if (gaitMap_.count(settings.steppingGait) == 0) {
    throw std::invalid_argument("[ProceduralMpcMotionManager] terrain gait '" + settings.steppingGait +
                                "' is not a gait template");
  }
  terrainGait_ = std::make_unique<TerrainGaitSupervisor>(settings);
  terrainMapTimeout_ = mapTimeout;
}

void ProceduralMpcMotionManager::setPerceivedTerrain(std::shared_ptr<const PerceivedTerrain> terrain) {
  std::lock_guard<std::mutex> lock(perceivedTerrainMutex_);
  perceivedTerrain_ = std::move(terrain);
}

void ProceduralMpcMotionManager::setTerrainStepSettings(const TerrainStepSettings& settings) {
  if (!settings.enabled) {
    stepPlanner_.reset();
    return;
  }
  if (!terrainGait_) {
    throw std::invalid_argument("[ProceduralMpcMotionManager] terrain-timed steps need the terrain gait supervisor");
  }
  stepPlanner_ = std::make_unique<TerrainStepPlanner>(settings);
  switchedModelReferenceManagerPtr_->setStepPlanning(true);
}

bool ProceduralMpcMotionManager::stepPlanningAllowed(scalar_t initTime) {
  std::shared_ptr<const PerceivedTerrain> terrain;
  {
    std::lock_guard<std::mutex> lock(perceivedTerrainMutex_);
    terrain = perceivedTerrain_;
  }
  return terrain && terrain->fresh(initTime, terrainMapTimeout_) &&
         switchedModelReferenceManagerPtr_->perceivedTerrainTrusted(initTime);
}

TerrainStepPlanner::Input ProceduralMpcMotionManager::stepPlannerInput(scalar_t initTime, const vector_t& initState,
                                                                       const vector4_t& command) {
  TerrainStepPlanner::Input input;
  input.time = initTime;
  {
    std::lock_guard<std::mutex> lock(perceivedTerrainMutex_);
    input.terrain = perceivedTerrain_;
  }
  const auto feet = switchedModelReferenceManagerPtr_->computeFeetPositions(initState);
  for (size_t foot = 0; foot < 2 && foot < feet.size(); ++foot) input.tires[foot] = feet[foot].head<2>();
  const scalar_t yaw = mpcRobotModelPtr_->getBaseOrientationEulerZYX(initState)(0);
  const vector2_t heading(std::cos(yaw), std::sin(yaw));
  input.direction = command(0) >= 0.0 ? heading : vector2_t(-heading);
  // The faster of the command and the base: a base running ahead of the command (it surges once a tire is up) must
  // not carry the other tire into its riser before the lift-off the command's pace would give.
  const vector2_t velocity = mpcRobotModelPtr_->getBaseComLinearVelocity(initState).head<2>();
  input.commandSpeed = std::abs(command(0));
  input.baseSpeed = velocity.dot(input.direction);
  input.speed = std::max(input.commandSpeed, input.baseSpeed);
  input.radius = switchedModelReferenceManagerPtr_->getContactGroundOffset();
  input.base = mpcRobotModelPtr_->getBasePose(initState).head<2>();
  input.height = command(2);  // the commanded base height
  return input;
}

void ProceduralMpcMotionManager::runStepPlanner(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                                                const vector4_t& command, bool allowed) {
  const auto& settings = stepPlanner_->settings();
  TerrainStepPlanner::Input input = stepPlannerInput(initTime, initState, command);

  // A planned step that has landed starts its tire's tread (the treads keep it from rolling back off the step).
  for (const auto& step : plannedSteps_) {
    if (step.touchDown <= initTime && step.edge.rise != 0.0 &&
        (!landedSteps_[step.foot] || step.touchDown > landedSteps_[step.foot]->touchDown)) {
      landedSteps_[step.foot] = step;
      landedSteps_[step.foot]->to = input.tires[step.foot];  // where it landed
    }
  }
  input.landed = landedSteps_;
  if (tireHistory_.empty() || initTime > tireHistory_.back().first + 0.005) {
    tireHistory_.emplace_back(initTime, input.tires);
  }
  while (!tireHistory_.empty() && tireHistory_.front().first < initTime - 2.0) tireHistory_.pop_front();
  input.history.assign(tireHistory_.begin(), tireHistory_.end());
  // Swings of the schedule that lift off within latchTime, or are in flight, stay: the solver already acts on them.
  // A pair's second step is final with its first (its double support decided once, from the prediction then): moved
  // later at every plan while the base waits, the solver would never move the base for it.
  const ModeSchedule schedule = gaitSchedulePtr_->getCurrentModeSchedule();
  scalar_t start = initTime + settings.minLeadTime;
  const size_t phases = schedule.modeSequence.size();
  const auto final = [&](const TerrainStepPlanner::Step& step) {
    return step.liftOff < initTime + settings.latchTime || step.waitFrom < initTime + settings.latchTime;
  };
  std::vector<TerrainStepPlanner::Step> pending;  // the planned steps after the latched ones
  for (const auto& step : plannedSteps_) {
    if (!final(step)) pending.push_back(step);
  }
  bool foreign = false;  // a later swing that is no planned step (another gait's): the schedule is respliced
  for (size_t foot = 0; foot < 2; ++foot) {
    for (size_t p = 0; p < phases; ++p) {
      if (modeNumber2StanceLeg(schedule.modeSequence[p])[foot]) continue;
      const size_t first = p;
      while (p + 1 < phases && !modeNumber2StanceLeg(schedule.modeSequence[p + 1])[foot]) ++p;
      const scalar_t liftOff = first == 0 ? -1e30 : schedule.eventTimes[first - 1];
      const scalar_t touchDown = p < schedule.eventTimes.size() ? schedule.eventTimes[p] : 1e30;
      if (touchDown <= initTime) continue;
      const auto match = std::find_if(plannedSteps_.begin(), plannedSteps_.end(), [&](const auto& step) {
        return step.foot == static_cast<int>(foot) && std::abs(step.liftOff - liftOff) < 1e-3;
      });
      if (liftOff >= initTime + settings.latchTime && (match == plannedSteps_.end() || !final(*match))) {
        foreign = foreign || std::none_of(pending.begin(), pending.end(), [&](const auto& step) {
          return step.foot == static_cast<int>(foot) && std::abs(step.liftOff - liftOff) < 1e-3;
        });
        continue;
      }
      TerrainStepPlanner::Step kept;
      if (match != plannedSteps_.end()) {
        kept = *match;
        if (std::abs(loggedLiftOff_[foot] - liftOff) > 1e-3) {
          loggedLiftOff_[foot] = liftOff;
          std::cout << "[TerrainStep] t=" << initTime << " " << (foot == 0 ? "left" : "right") << " lift-off "
                    << kept.liftOff << " at (" << kept.from.x() << ", " << kept.from.y() << "), touchdown "
                    << kept.touchDown << " at (" << kept.to.x() << ", " << kept.to.y() << "): edge "
                    << kept.edge.rise << " m at (" << kept.edgePoint.x() << ", " << kept.edgePoint.y() << ")"
                    << (kept.late ? ", late" : "") << (kept.pinsOther ? ", the other tire stands" : "")
                    << (kept.waitFrom < kept.liftOff ? ", stood from " + std::to_string(kept.waitFrom) : "")
                    << std::endl;
        }
      } else {  // a swing of another gait: it lands where the rolling base carries it, at the height it left
        kept.foot = static_cast<int>(foot);
        kept.liftOff = liftOff;
        kept.touchDown = touchDown;
        kept.from = input.tires[foot];
        kept.to = input.tires[foot] + input.speed * std::max(0.0, touchDown - initTime) * input.direction;
        const auto height = input.terrain ? input.terrain->tireContactHeight(kept.from, input.direction, input.radius)
                                          : std::optional<double>{};
        kept.liftOffHeight = kept.landingHeight = height.value_or(0.0);
      }
      input.latched.push_back(kept);
      start = std::max(start, std::min(touchDown, finalTime));
    }
  }

  input.previous = pending;
  const auto plan = allowed ? stepPlanner_->plan(input) : TerrainStepPlanner::Plan{};
  const auto& fresh = plan.steps;
  if (plan.blocked && (plan.reason != loggedBlockReason_ || initTime > loggedBlockTime_ + 1.0)) {
    loggedBlockReason_ = plan.reason;
    loggedBlockTime_ = initTime;
    std::cout << "[TerrainStep] t=" << initTime << " blocked " << plan.blockedDistance << " m ahead: " << plan.reason
              << std::endl;
  }
  if (plan.relaxed && initTime > loggedRelaxTime_ + 1.0) {
    loggedRelaxTime_ = initTime;
    std::cout << "[TerrainStep] t=" << initTime << " a pair's second step is out of the legs' reach; kept, since its "
              << "tire cannot stay behind the edge" << std::endl;
  }
  // The schedule is respliced only when the steps or their timing changed (the planner keeps a step's timing within
  // timingTolerance); their landings, apexes and treads follow the map at every plan.
  bool changed = foreign || fresh.size() != pending.size();
  for (size_t k = 0; !changed && k < fresh.size(); ++k) {
    changed = fresh[k].foot != pending[k].foot || std::abs(fresh[k].liftOff - pending[k].liftOff) > 1e-3 ||
              std::abs(fresh[k].touchDown - pending[k].touchDown) > 1e-3;
  }
  if (changed) {
    if (fresh.empty()) {
      gaitSchedulePtr_->insertModeSequenceTemplate(gaitMap_.at(restGait_), start, finalTime);
    } else {
      std::vector<scalar_t> times{0.0};
      std::vector<size_t> modes;
      scalar_t end = start;
      for (const auto& step : fresh) {
        if (step.liftOff > end + 1e-3) {
          modes.push_back(ModeNumber::STANCE);
          times.push_back(step.liftOff - start);
        }
        modes.push_back(step.foot == 0 ? ModeNumber::RF : ModeNumber::LF);
        times.push_back(step.touchDown - start);
        end = step.touchDown;
      }
      modes.push_back(ModeNumber::STANCE);
      times.push_back(end - start + 0.05);
      ModeSequenceTemplate sequence(times, modes);  // the swing heights come from the plan (applyPerceivedTerrain)
      gaitSchedulePtr_->insertModeSequenceTemplate(sequence, start, start + times.back() - 1e-3);
      gaitSchedulePtr_->insertModeSequenceTemplate(gaitMap_.at(restGait_), start + times.back(),
                                                   start + times.back() + 0.5);
    }
  }
  pending = fresh;
  plannedSteps_ = input.latched;
  plannedSteps_.insert(plannedSteps_.end(), pending.begin(), pending.end());
  switchedModelReferenceManagerPtr_->setFootholdRegions(plan.regions, input.direction);
  switchedModelReferenceManagerPtr_->setPlannedSteps(plannedSteps_, settings.weight, settings.stanceHoldTime,
                                                     settings.stanceHoldWeight, initTime);
  stepPlanDisplay_.time = initTime;
  stepPlanDisplay_.direction = input.direction;
  stepPlanDisplay_.tires = input.tires;
  const auto& grounds = switchedModelReferenceManagerPtr_->getContactGroundHeights();
  stepPlanDisplay_.grounds = {grounds[0], grounds[1]};
  stepPlanDisplay_.steps = plannedSteps_;
  stepPlanDisplay_.regions = plan.regions;
}

bool ProceduralMpcMotionManager::updateTerrainGait(scalar_t initTime, const vector_t& initState,
                                                   const vector4_t& command) {
  if (!terrainGait_) return false;
  TerrainGaitSupervisor::Input input;
  input.time = initTime;
  {
    std::lock_guard<std::mutex> lock(perceivedTerrainMutex_);
    input.terrain = perceivedTerrain_;
  }
  input.mapTimeout = terrainMapTimeout_;
  input.mapTrusted = switchedModelReferenceManagerPtr_->perceivedTerrainTrusted(initTime);
  const auto feet = switchedModelReferenceManagerPtr_->computeFeetPositions(initState);
  for (size_t foot = 0; foot < 2 && foot < feet.size(); ++foot) input.tires[foot] = feet[foot].head<2>();
  const vector3_t euler = mpcRobotModelPtr_->getBaseOrientationEulerZYX(initState);  // yaw, pitch, roll
  input.yaw = euler(0);
  input.roll = euler(2);
  const vector3_t velocity = mpcRobotModelPtr_->getBaseComLinearVelocity(initState);
  input.lateralVelocity = -std::sin(input.yaw) * velocity(0) + std::cos(input.yaw) * velocity(1);
  input.command << command(0), command(1), command(3);
  const auto decision = terrainGait_->update(input);
  if (decision.stepping != loggedTerrainStepping_ ||
      (decision.stepping && decision.reason != terrainGaitReason_ &&
       decision.reason != TerrainGaitSupervisor::Reason::Dwell)) {
    std::cout << "[TerrainGait] t=" << initTime << " " << (decision.stepping ? terrainGait_->settings().steppingGait
                                                                              : gaitModeStates_[0].gaitCommand)
              << " (" << TerrainGaitSupervisor::name(decision.reason) << ")";
    if (decision.reason == TerrainGaitSupervisor::Reason::Edge) {
      std::cout << ": jump " << decision.edge.height << " m at " << decision.edge.distance << " m on the "
                << (decision.track == 0 ? "left" : "right") << " track";
    } else if (decision.reason == TerrainGaitSupervisor::Reason::Unknown) {
      std::cout << ": unknown from " << decision.edge.unknownDistance << " m on the "
                << (decision.track == 0 ? "left" : "right") << " track";
    } else if (decision.reason == TerrainGaitSupervisor::Reason::Balance) {
      std::cout << ": lateral " << input.lateralVelocity << " m/s, roll " << input.roll << " rad";
    }
    std::cout << (decision.mapFresh ? "" : ", no fresh map") << std::endl;
  }
  loggedTerrainStepping_ = decision.stepping;
  if (decision.reason != TerrainGaitSupervisor::Reason::Dwell) terrainGaitReason_ = decision.reason;
  return decision.stepping;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

bool ProceduralMpcMotionManager::runJump(const std::string& request, scalar_t initTime, scalar_t finalTime,
                                         const vector_t& initState, const vector4_t& command) {
  const bool pressed = request == "jump";
  const bool rising = pressed && !jumpRequestHeld_;
  jumpRequestHeld_ = pressed;
  const auto& robot = *mpcRobotModelPtr_;
  const auto& config = referenceConfig_.jump;
  const auto posture = [this](double h) -> vector_t {
    const auto& heights = referenceConfig_.postureHeights;
    const auto& rows = referenceConfig_.postureJointStates;
    if (h <= heights.front()) { return rows.front(); }
    const auto upper = std::upper_bound(heights.begin(), heights.end(), h);
    if (upper == heights.end()) { return rows.back(); }
    const size_t i = upper - heights.begin();
    const double a = (h - heights[i-1]) / (heights[i] - heights[i-1]);
    return (1-a)*rows[i-1] + a*rows[i];
  };
  // Each leg takes the row of its own length: the leg height h above the tires' mean ground, less its tire's ground
  // offset (jumpGroundOffset_, zero on level ground), so on uneven ground both tires leave and meet their own ground.
  const auto legPosture = [this, &posture](double h) -> vector_t {
    vector_t q = posture(h);
    if (jumpGroundOffset_[0] == 0.0 && jumpGroundOffset_[1] == 0.0) { return q; }
    const vector_t left = posture(h - jumpGroundOffset_[0]);
    const vector_t right = posture(h - jumpGroundOffset_[1]);
    for (Eigen::Index j = 0; j < q.size(); ++j) {
      const int side = referenceConfig_.legSides[static_cast<size_t>(j)];
      q(j) = side > 0 ? left(j) : (side < 0 ? right(j) : q(j));
    }
    return q;
  };
  // The commanded forward speed and yaw rate within the start limits (the tires cannot roll sideways).
  const vector2_t carried(std::clamp(command(0), -config.maxStartSpeed, config.maxStartSpeed),
                          std::clamp(command(3), -config.maxStartYawRate, config.maxStartYawRate));
  if (jump_ && initTime >= jumpStartTime_ + jump_->duration()) {
    // Driving resumes from the carried speed and yaw rate at the jump's end height, ramping to the command.
    walkingVelocityTarget_.resetFilterTo(vector4_t(jumpTwist_(0), 0.0, jump_->endHeight, jumpTwist_(1)));
    jump_.reset();
    switchedModelReferenceManagerPtr_->setJumpFlightWindow(INFINITY, INFINITY);
    std::cout << "[Jump] Recovery complete; returned to wheel balance." << std::endl;
  }
  if (rising && !jump_) {
    jumpPending_ = true;
    jumpPendingSince_ = initTime;
    jumpWaitReason_.clear();
    // While it waits, the robot drives only as a jump can carry: no sideways speed (a stepping gait winds down to
    // wheel_drive), the forward speed and yaw rate within the start limits.
    walkingVelocityTarget_.setTwistBound(vector3_t(config.maxStartSpeed, 0.0, config.maxStartYawRate));
  }
  if (jumpPending_ && !jump_) {
    auto pose = robot.getBasePose(initState);
    const auto velocity = robot.getBaseComVelocity(initState);  // world [vx, vy, vz], Euler rates [yaw, pitch, roll]
    const auto& swing = *switchedModelReferenceManagerPtr_->getSwingTrajectoryPlanner();
    const double leftGround = swing.getZpositionConstraint(0, initTime);
    const double rightGround = swing.getZpositionConstraint(1, initTime);
    const double supportHeight = 0.5*(leftGround + rightGround);
    const double forward = std::cos(pose(3))*velocity(0) + std::sin(pose(3))*velocity(1);
    const double lateral = -std::sin(pose(3))*velocity(0) + std::cos(pose(3))*velocity(1);
    const double height = pose(2) - supportHeight;
    const double maxVerticalSpeed = std::max(0.15, referenceConfig_.commandRateLimits(2));
    // Uneven ground needs a posture row per leg (legSides) and a start at rest: moving, the tires land elsewhere.
    const bool perLeg = referenceConfig_.legSides.size() == static_cast<size_t>(robot.getJointDim());
    const bool moving = std::max(std::abs(forward), std::abs(carried(0))) > 0.15 ||
                        std::max(std::abs(velocity(3)), std::abs(carried(1))) > 0.20;
    const double maxGroundDifference = perLeg && !moving ? config.maxGroundHeightDifference : 0.01;
    // Both tires stay down until the jump starts 0.1 s from now.
    const auto& schedule = gaitSchedulePtr_->getCurrentModeSchedule();
    bool stance = schedule.modeAtTime(initTime) == STANCE;
    for (const double event : schedule.eventTimes) {
      if (event > initTime && event < initTime + 0.10) { stance = stance && schedule.modeAtTime(event + 1e-6) == STANCE; }
    }
    std::string wait;
    if (getTargetMode() != TargetMode::BaseTwist) { wait = "not in base_twist"; }
    else if (std::abs(pose(4)) > 0.12 || std::abs(pose(5)) > 0.12) { wait = "tilted"; }
    else if (velocity.tail<2>().norm() > 0.20) { wait = "pitching or rolling"; }
    else if (std::abs(lateral) > 0.10 || !stance) { wait = "moving sideways or stepping"; }
    else if (std::abs(forward) > config.maxStartSpeed + 0.05) { wait = "faster than maxStartSpeed"; }
    else if (std::abs(velocity(3)) > config.maxStartYawRate + 0.10) { wait = "turning faster than maxStartYawRate"; }
    else if (std::abs(velocity(2)) > maxVerticalSpeed) { wait = "moving vertically"; }
    else if (std::abs(leftGround - rightGround) > maxGroundDifference) { wait = "tire grounds apart"; }
    std::unique_ptr<JumpReference> jump;
    if (!wait.empty() && wait != jumpWaitReason_) {
      std::cout << "[Jump] Waiting: " << wait << " (height " << height << " m, forward/lateral " << forward << "/"
                << lateral << " m/s, yaw rate " << velocity(3) << " rad/s)." << std::endl;
    }
    jumpWaitReason_ = wait;
    if (!wait.empty()) {
      if (initTime - jumpPendingSince_ > jumpWaitTime_ || getTargetMode() != TargetMode::BaseTwist) {
        std::cout << "[Jump] Rejected after " << initTime - jumpPendingSince_ << " s: " << wait << " (forward/lateral "
                  << forward << "/" << lateral << " m/s, yaw rate " << velocity(3) << " rad/s, height " << height
                  << " m, tire grounds " << std::abs(leftGround - rightGround) << " m apart, limits "
                  << config.maxStartSpeed << " m/s, " << config.maxStartYawRate << " rad/s, " << maxGroundDifference
                  << " m)." << std::endl;
        endJumpWait();
      }
    } else {
      endJumpWait();
      jumpGroundOffset_[0] = perLeg && !moving ? leftGround - supportHeight : 0.0;
      jumpGroundOffset_[1] = perLeg && !moving ? rightGround - supportHeight : 0.0;
      jumpSupportHeight_ = supportHeight;
      auto settings = config;
      pose(4) = pose(5) = 0.0;  // CoM offsets of the level trunk the reference holds
      vector_t postureState = initState;
      robot.setBasePose(postureState, pose);
      robot.setJointAngles(postureState, legPosture(settings.takeoffHeight));
      const double takeoffOffset = switchedModelReferenceManagerPtr_->getCenterOfMassOffsetAndRate(postureState)(0);
      // The posture at the base apex: the tuck, or in foot-clearance mode the leg height at mid-flight.
      const double apexLeg = settings.footClearance > 0.0
          ? referenceConfig_.defaultBaseHeight + settings.apexRise - settings.footClearance * JumpReference(settings,
                referenceConfig_.defaultBaseHeight).footProfile(0.5)
          : settings.tuckHeight;
      robot.setJointAngles(postureState, legPosture(apexLeg));
      const double tuckOffset = switchedModelReferenceManagerPtr_->getCenterOfMassOffsetAndRate(postureState)(0);
      // apexRise remains a desired BASE rise even though the flight is planned for the whole-body CoM.
      settings.apexRise += tuckOffset - takeoffOffset;
      // The flight is the nominal one at any start: the crouch starts where the base is at the start (0.1 s on, at
      // its vertical speed) and the recovery ends at the commanded height.
      const double lead = 0.10;
      const double startSpeed = std::clamp(velocity(2), -maxVerticalSpeed, maxVerticalSpeed);
      jump = std::make_unique<JumpReference>(settings, referenceConfig_.defaultBaseHeight, height + lead*startSpeed,
                                             startSpeed, command(2));
      // Each leg's row must stay inside the posture table: posture() would clamp it and that tire miss its ground.
      const double offset = std::max(std::abs(jumpGroundOffset_[0]), std::abs(jumpGroundOffset_[1]));
      double lowest = INFINITY, highest = -INFINITY;
      for (double t = 0.0; t <= jump->duration(); t += 0.005) {
        lowest = std::min(lowest, jump->sample(t).legHeight);
        highest = std::max(highest, jump->sample(t).legHeight);
      }
      if (lowest - offset < referenceConfig_.postureHeights.front() - 1e-9 ||
          highest + offset > referenceConfig_.postureHeights.back() + 1e-9) {
        std::cout << "[Jump] Rejected: with the tire grounds " << 2*offset << " m apart, a leg's posture leaves the "
                  << "posture table (leg heights " << lowest << " to " << highest << " m)." << std::endl;
        jump.reset();
        jumpGroundOffset_[0] = jumpGroundOffset_[1] = 0.0;
      } else {
        jumpAnchor_ = postureState;
        jumpStartTime_ = initTime + lead;
        jumpTwist_ = carried;
      }
    }
    if (jump) {
      jump_ = std::move(jump);
      const double takeoff = jumpStartTime_ + jump_->takeoffTime();
      const double touchdown = jumpStartTime_ + jump_->touchdownTime();
      const double end = jumpStartTime_ + jump_->duration();
      ModeSequenceTemplate sequence({0.0, jump_->takeoffTime(), jump_->touchdownTime(), jump_->duration()},
                                    {STANCE, FLY, STANCE});
      gaitSchedulePtr_->insertModeSequenceTemplate(sequence, jumpStartTime_, end - 1e-3);
      gaitSchedulePtr_->insertModeSequenceTemplate(gaitMap_.at(restGait_), end, end + 0.5);
      switchedModelReferenceManagerPtr_->setJumpFlightWindow(takeoff, touchdown, jumpStartTime_, end);
      currentGaitMode_ = 0;
      currentGaitCommand_ = lastGaitCommand_ = restGait_;
      requestedGaitActive_ = false;
      std::cout << "[Jump] start=" << jumpStartTime_ << " takeoff=" << takeoff << " touchdown=" << touchdown
                << " end=" << end << " nominal takeoff vz=" << jump_->takeoffVelocity << " ground offsets L/R="
                << jumpGroundOffset_[0] << "/" << jumpGroundOffset_[1] << " waited=" << initTime - jumpPendingSince_
                << " speed=" << jumpTwist_(0) << " yaw rate=" << jumpTwist_(1) << " height " << jump_->startHeight
                << " -> " << jump_->endHeight << std::endl;
    }
  }
  if (!jump_) { return false; }

  const double takeoff = jumpStartTime_ + jump_->takeoffTime();
  const double touchdown = jumpStartTime_ + jump_->touchdownTime();
  // On the ground the jump follows the command (within the start limits); in flight nothing can change the
  // horizontal momentum, so the reference keeps the takeoff values.
  if (initTime < takeoff || initTime >= touchdown) { jumpTwist_ = carried; }
  TargetTrajectories targets;
  vector_t takeoffState = jumpAnchor_;
  robot.setJointAngles(takeoffState, legPosture(jump_->settings.takeoffHeight));
  const double takeoffComOffset = switchedModelReferenceManagerPtr_->getCenterOfMassOffsetAndRate(takeoffState)(0);
  // Horizontal motion from the current pose, integrated from the carried twist like the driving reference; the
  // base_twist cost tracks its velocities, not the pose. Absolute, repeatable vertical timing: sampling never
  // reanchors the jump at the current height mid-flight.
  const auto current = robot.getBasePose(initState);
  double x = current(0), y = current(1), yaw = current(3), previous = initTime;
  for (double t = initTime; t <= finalTime + 0.01; t += 0.01) {
    const double time = std::min(t, finalTime);
    const double dt = time - previous;
    previous = time;
    x += jumpTwist_(0) * std::cos(yaw + 0.5*jumpTwist_(1)*dt) * dt;
    y += jumpTwist_(0) * std::sin(yaw + 0.5*jumpTwist_(1)*dt) * dt;
    yaw += jumpTwist_(1) * dt;
    const double phase = time - jumpStartTime_;
    const auto s = jump_->sample(phase);
    vector_t state = jumpAnchor_;
    vector6_t pose;
    pose << x, y, jumpSupportHeight_ + s.height, yaw, 0.0, 0.0;
    robot.setBasePose(state, pose);
    vector6_t baseVelocity;
    baseVelocity << jumpTwist_(0) * std::cos(yaw), jumpTwist_(0) * std::sin(yaw), s.velocity, jumpTwist_(1), 0.0, 0.0;
    state.segment<6>(robot.getBaseComVelocityStartindex()) = baseVelocity;
    robot.setJointAngles(state, legPosture(s.legHeight));
    const double eps = 1e-4;
    vector_t input = vector_t::Zero(robot.getInputDim());
    robot.setJointVelocities(state, input, (legPosture(jump_->sample(phase+eps).legHeight) -
                                          legPosture(jump_->sample(phase-eps).legHeight)) / (2*eps));
    if (phase >= jump_->takeoffTime() && phase < jump_->touchdownTime()) {
      // Only the whole-body CoM is ballistic. Tucking changes its offset from the base.
      // Correct both base height and velocity, so posture tracking does not fight conservation of momentum.
      auto offset = switchedModelReferenceManagerPtr_->getCenterOfMassOffsetAndRate(state);
      if (jump_->settings.footClearance > 0.0) {
        // Foot-clearance mode: the tires keep their clearance below the corrected base (one fixed-point pass).
        robot.setJointAngles(state, legPosture(s.height + takeoffComOffset - offset(0) - s.clearance));
        offset = switchedModelReferenceManagerPtr_->getCenterOfMassOffsetAndRate(state);
      }
      pose(2) += takeoffComOffset - offset(0);
      robot.setBasePose(state, pose);
      state(robot.getBaseComVelocityStartindex() + 2) -= offset(1);
    }
    targets.timeTrajectory.push_back(time);
    targets.stateTrajectory.push_back(std::move(state));
    targets.inputTrajectory.push_back(std::move(input));
    if (time >= finalTime) { break; }
  }
  switchedModelReferenceManagerPtr_->setTargetTrajectories(std::move(targets));
  return true;
}

void ProceduralMpcMotionManager::runStairClimbing(scalar_t initTime, const vector_t& initState) {
  if (!activeStairClimbingPlan_) {
    std::shared_ptr<const StairClimbingConfig> config;
    {
      std::lock_guard<std::mutex> lock(stairClimbingConfigMutex_);
      config = stairClimbingConfig_;
    }
    if (!config) {
      std::cerr << "[ProceduralMpcMotionManager] StairClimb mode selected but no stair climbing config is loaded." << std::endl;
      return;
    }

    // Anchor the plan at the current solver time, starting from the current base pose.
    const vector6_t basePose = mpcRobotModelPtr_->getBasePose(initState);
    auto plan = std::make_shared<const StairClimbingPlan>(*config, initTime, basePose, *mpcRobotModelPtr_, referenceConfig_);

    // Insert the full (non-periodic) climb sequence once, then park the stored
    // template on stance so the schedule extends with stance after the climb.
    gaitSchedulePtr_->insertModeSequenceTemplate(plan->getModeSequenceTemplate(), initTime, plan->getFinalTime() - 1e-3);
    gaitSchedulePtr_->insertModeSequenceTemplate(gaitMap_.at(restGait_), plan->getFinalTime(), plan->getFinalTime() + 0.5);

    switchedModelReferenceManagerPtr_->setStairClimbingPlan(plan);
    activeStairClimbingPlan_ = std::move(plan);
    stairClimbFinishedLogged_ = false;

    // Park the velocity-gait FSM while the fixed sequence runs.
    currentGaitMode_ = 0;
    currentGaitCommand_ = lastGaitCommand_ = restGait_;

    std::cout << "[ProceduralMpcMotionManager] Stair climbing started at t=" << initTime << ", finishes at t="
              << activeStairClimbingPlan_->getFinalTime() << std::endl;
  }

  // The plan's base reference covers the whole climb with absolute times; the
  // solver interpolates (and holds the final state after the climb ends).
  switchedModelReferenceManagerPtr_->setTargetTrajectories(TargetTrajectories(activeStairClimbingPlan_->getBaseTargetTrajectories()));

  if (!stairClimbFinishedLogged_ && initTime > activeStairClimbingPlan_->getFinalTime()) {
    std::cout << "[ProceduralMpcMotionManager] Stair climbing sequence finished; holding stance on the last step." << std::endl;
    stairClimbFinishedLogged_ = true;
  }
}

}  // namespace ocs2::humanoid
