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

#include "legged_robot_mpc_controller/mpc/common/reference_manager/SwitchedModelReferenceManager.h"

#include <legged_robot_mpc_controller/mpc/common/model/DynamicsHelperFunctions.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

namespace ocs2::humanoid {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
SwitchedModelReferenceManager::SwitchedModelReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                             std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                             const PinocchioInterface& pinocchioInterface,
                                                             const MpcRobotModelBase<scalar_t>& mpcRobotModel)
    : ReferenceManager(TargetTrajectories(), ModeSchedule()),
      gaitSchedulePtr_(std::move(gaitSchedulePtr)),
      swingTrajectoryPtr_(std::move(swingTrajectoryPtr)),
      // The reference manager gets a copy of the pinocchio model to use for initializing the ground height
      pinocchioInterface_(pinocchioInterface),
      mpcRobotModelPtr_(&mpcRobotModel) {}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
contact_flag_t SwitchedModelReferenceManager::getContactFlags(scalar_t time) const {
  return modeNumber2StanceLeg(this->getModeSchedule().modeAtTime(time));
}

vector2_t SwitchedModelReferenceManager::getCenterOfMassOffsetAndRate(const vector_t& state) {
  const auto q = mpcRobotModelPtr_->getGeneralizedCoordinates(state);
  vector_t v = vector_t::Zero(pinocchioInterface_.getModel().nv);
  v.head<6>() = mpcRobotModelPtr_->getBaseComVelocity(state);
  v.tail(mpcRobotModelPtr_->getJointDim()) =
      mpcRobotModelPtr_->getJointVelocities(state, vector_t::Zero(mpcRobotModelPtr_->getInputDim()));
  auto& data = pinocchioInterface_.getData();
  pinocchio::centerOfMass(pinocchioInterface_.getModel(), data, q, v);
  return {data.com[0](2) - mpcRobotModelPtr_->getBasePose(state)(2),
          data.vcom[0](2) - mpcRobotModelPtr_->getBaseComVelocity(state)(2)};
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

scalar_t SwitchedModelReferenceManager::getPhaseVariable(scalar_t time) const {
  // This feeds the arm-swing reference through getDesiredState(), so it runs on
  // every solver iteration. It used to dereference unconditionally: *it is out of
  // bounds when `time` is past the last event (it == end()), and *(it - 1) is out
  // of bounds when `time` precedes the first (it == begin()). Both happen in
  // normal operation, because the cost is evaluated across a horizon that can
  // extend beyond the schedule that was planned for it. The values read were
  // whatever happened to be adjacent in memory, which could make the phase
  // variable - and hence the commanded arm angles - jump arbitrarily.
  const auto& eventTimes = modeSchedule_.eventTimes;
  if (eventTimes.empty()) {
    return 0.0;
  }
  const auto it = std::upper_bound(eventTimes.begin(), eventTimes.end(), time);
  if (it == eventTimes.begin() || it == eventTimes.end()) {
    // Outside the planned schedule there is no meaningful phase; report the start
    // of the cycle rather than extrapolating from out-of-range samples.
    return 0.0;
  }
  const scalar_t nextEventTime = *it;
  const scalar_t prevEventTime = *(it - 1);
  const scalar_t cycleDuration = nextEventTime - prevEventTime;
  if (!(cycleDuration > 0.0)) {
    return 0.0;  // coincident events: no phase to interpolate, and no division
  }

  if (modeSchedule_.modeAtTime(time) == LF) {
    return (0.5 * (time - prevEventTime) / cycleDuration);
  } else if (modeSchedule_.modeAtTime(time) == RF) {
    return (0.5 + 0.5 * (time - prevEventTime) / cycleDuration);
  } else {
    if (modeSchedule_.modeAtTime(prevEventTime - 0.01) == LF) {
      return 0.5;
    } else {
      return 0;
    }
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t SwitchedModelReferenceManager::adaptToCurrentGroundHeight(TargetTrajectories& targetTrajectories,
                                                                   const vector_t& initState,
                                                                   size_t initMode) {
  // The ground under each contact in measured contact: its frame's height less the frame's height above the ground
  // (the wheel radius for wheel centres). A contact in the air keeps the ground it left.
  updateFramePlacements<scalar_t>(mpcRobotModelPtr_->getGeneralizedCoordinates(initState), pinocchioInterface_);
  const auto contactPositions = getContactPositions<scalar_t>(pinocchioInterface_, *mpcRobotModelPtr_);
  const contact_flag_t measuredContacts = modeNumber2StanceLeg(initMode);
  scalar_t terrainHeight = 0.0;
  size_t numInContact = 0;
  for (size_t i = 0; i < N_CONTACTS; ++i) {
    if (measuredContacts[i] && std::isfinite(contactPositions[i](2))) {
      contactGroundHeights_[i] = contactPositions[i](2) - contactGroundOffset_;
      terrainHeight += contactGroundHeights_[i];
      ++numInContact;
    }
  }
  if (numInContact > 0) {
    terrainHeight /= static_cast<scalar_t>(numInContact);
  } else {
    terrainHeight = std::numeric_limits<scalar_t>::quiet_NaN();  // flight: hold the last value below
  }

  // This value is the swing planner's ground reference and the base-height target
  // offset, so pinning it to zero hard-codes a flat floor at the world origin -
  // the estimate above was computed and then thrown away. That is the single
  // thing preventing the stack from walking on sloped or stepped ground, no
  // matter how well the state estimator tracks the terrain: the swing foot would
  // still be aimed at z = 0.
  //
  // Off by default because every gain in this configuration was tuned against the
  // flat assumption, and because the estimate is only as good as the foot heights
  // the estimator supplies - on flat ground it is strictly worse than the
  // constant it replaces. Turn it on together with an InEKF height source that
  // does not itself assume a flat plane ("inekf" or "anchored"; "kinematic" and
  // "blend" both pin the feet to groundZ and would defeat the point).
  if (!useTerrainHeightEstimate_) {
    terrainHeight = 0.0;
  } else if (!std::isfinite(terrainHeight)) {
    terrainHeight = previousGroundHeightEstimate_;  // never feed a NaN to the planner
  } else {
    // Rate-limit per solve: a mis-detected contact can otherwise step the
    // reference by most of a leg length in one iteration, which the swing planner
    // turns into an impossible foot trajectory.
    terrainHeight = std::clamp(terrainHeight,
                               previousGroundHeightEstimate_ - maxTerrainHeightStep_,
                               previousGroundHeightEstimate_ + maxTerrainHeightStep_);
  }

  // adapt target Trajectories to current terrain height
  // Since they are published in the past the current observations ground height might have drifted.

  // Adapt the ground height difference for every state in the target Trajectories.
  // The height difference between last update and the current update is applied here
  // to prevent applying the same difference twice in case the trajectories have not been updated.
  for (size_t i = 0; i < targetTrajectories.stateTrajectory.size(); i++) {
    vector_t& targetState = targetTrajectories.stateTrajectory[i];
    scalar_t heightDifference = terrainHeight - previousGroundHeightEstimate_;
    mpcRobotModelPtr_->adaptBasePoseHeight(targetState, heightDifference);
  }
  previousGroundHeightEstimate_ = terrainHeight;
  return terrainHeight;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

vector_t SwitchedModelReferenceManager::getDesiredState(const TargetTrajectories& targetTrajectories,
                                                        const vector_t& state,
                                                        scalar_t time) const {
  vector_t xNominal = targetTrajectories.getDesiredState(time);

  if (armSwing_.enabled) {
    vector_t desiredJointAngles = mpcRobotModelPtr_->getJointAngles(xNominal);
    addArmSwingOffsets(desiredJointAngles, xNominal, state, time);
    mpcRobotModelPtr_->setJointAngles(xNominal, desiredJointAngles);
  }
  return xNominal;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwitchedModelReferenceManager::addArmSwingOffsets(vector_t& desiredJointAngles,
                                                       const vector_t& xNominal,
                                                       const vector_t& state,
                                                       scalar_t time) const {
  // ------------------------------------------------------------------------
  // Phase-1 law: an open-loop sinusoid locked to the gait phase and scaled by
  // the commanded forward speed. Standing still (speed 0) leaves the arms
  // exactly at the nominal posture, which is what keeps them hanging at the
  // sides instead of drifting.
  //
  // ------------------------------------------------------------------------
  const scalar_t phaseVariable = this->getPhaseVariable(time);
  const vector3_t linVelCommand = mpcRobotModelPtr_->getBaseComLinearVelocity(xNominal);
  const scalar_t currentEulerZ = mpcRobotModelPtr_->getBasePose(state)[3];

  // Commanded velocity resolved into the heading frame: the swing follows how
  // fast the robot is asked to walk FORWARD, not how fast it moves in world x.
  const scalar_t localVelXCommand =
      (std::cos(currentEulerZ) * linVelCommand[0] + std::sin(currentEulerZ) * linVelCommand[1]);

  const scalar_t gaitCycleFactor =
      std::sin(2.0 * M_PI * (phaseVariable - armSwing_.phaseOffset)) * localVelXCommand;

  // The MPC carries no self-collision constraint, so this clamp is the only
  // thing holding the arm reference inside the envelope that was measured
  // collision-free on the model. It has no effect at ordinary walking speeds
  // (0.15 rad per m/s against a 0.6 rad bound); it exists so that a large speed
  // command, or a future phase-2 law, cannot drive the hands into the hips.
  const auto clampToEnvelope = [this](scalar_t offset) {
    return std::max(-armSwing_.maxOffset, std::min(armSwing_.maxOffset, offset));
  };
  const scalar_t shoulderOffset = clampToEnvelope(armSwing_.shoulderPitchAmplitude * gaitCycleFactor);
  const scalar_t elbowOffset = clampToEnvelope(armSwing_.elbowAmplitude * gaitCycleFactor);

  // Antisymmetric across the body: the arms counter-swing, so their net linear
  // momentum cancels while the pair still applies a yaw moment opposing the one
  // the swinging leg generates.
  const ModelSettings& modelSettings = mpcRobotModelPtr_->modelSettings;
  if (!modelSettings.hasArmSwingJoints) {
    return;
  }
  desiredJointAngles[modelSettings.j_l_shoulder_y_index] += -shoulderOffset;
  desiredJointAngles[modelSettings.j_r_shoulder_y_index] += shoulderOffset;
  desiredJointAngles[modelSettings.j_l_elbow_y_index] += -elbowOffset;
  desiredJointAngles[modelSettings.j_r_elbow_y_index] += elbowOffset;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwitchedModelReferenceManager::modifyReferences(scalar_t initTime,
                                                     scalar_t finalTime,
                                                     const vector_t& initState,
                                                     size_t initMode,
                                                     TargetTrajectories& targetTrajectories,
                                                     ModeSchedule& modeSchedule) {
  // Swap in the latest external targets on the solver thread before the costs read them.
  externalJointTargets_.updateFromBuffer();
  stairClimbingPlan_.updateFromBuffer();
  terrainWalkActive_.updateFromBuffer();
  baseTrackingMode_.updateFromBuffer();
  perceivedTerrain_.updateFromBuffer();
  perceivedTerrainActive_ = false;

  const auto timeHorizon = finalTime - initTime;
  modeSchedule = gaitSchedulePtr_->getModeSchedule(initTime - timeHorizon, finalTime + timeHorizon);
  const auto& swingHeights = gaitSchedulePtr_->getSwingHeightSequence();

  const auto& stairPlan = stairClimbingPlan_.get();
  if (stairPlan) {
    // Fixed-sequence stair climbing: feed the planned per-phase support heights
    // to the swing planner instead of the flat-ground estimate.
    feet_array_t<scalar_array_t> liftOffHeightSequence;
    feet_array_t<scalar_array_t> touchDownHeightSequence;
    stairPlan->getHeightSequences(modeSchedule, liftOffHeightSequence, touchDownHeightSequence);
    swingTrajectoryPtr_->update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, swingHeights);
  } else if (isTerrainWalkActive()) {
    // Terrain-aware walking: re-plan the footsteps over the ground-truth
    // terrain for the current window, terrain-adapt the base height reference,
    // and feed the planned support heights to the swing planner.
    auto& planner = *terrainFootholdPlannerPtr_;
    planner.update(modeSchedule, targetTrajectories, computeFeetPositions(initState), initState, initTime, *mpcRobotModelPtr_);

    // Resolve the changing support height throughout the horizon, not only at the
    // command trajectory's three knots. Position and vertical velocity share the same smooth support path.
    const TargetTrajectories originalTargets = targetTrajectories;
    targetTrajectories.timeTrajectory.clear();
    targetTrajectories.stateTrajectory.clear();
    targetTrajectories.inputTrajectory.clear();
    for (scalar_t time = initTime; time < finalTime - 1e-6; time += 0.05) {
      targetTrajectories.timeTrajectory.push_back(time);
      targetTrajectories.stateTrajectory.push_back(originalTargets.getDesiredState(time));
      targetTrajectories.inputTrajectory.push_back(originalTargets.getDesiredInput(time));
    }
    targetTrajectories.timeTrajectory.push_back(finalTime);
    targetTrajectories.stateTrajectory.push_back(originalTargets.getDesiredState(finalTime));
    targetTrajectories.inputTrajectory.push_back(originalTargets.getDesiredInput(finalTime));

    // Keep the velocity-command trajectory on the flat approach. Near the
    // terrain, constrain its lead over the planned support and adapt its height
    // using committed swing footholds. This preserves persistent forward intent
    // instead of rebuilding the reference origin from measured feet every solve.
    const size_t velStart = mpcRobotModelPtr_->getBaseComVelocityStartindex();
    for (size_t i = 0; i < targetTrajectories.stateTrajectory.size(); ++i) {
      vector_t& targetState = targetTrajectories.stateTrajectory[i];
      const scalar_t knotTime = targetTrajectories.timeTrajectory[i];
      vector6_t basePose = mpcRobotModelPtr_->getBasePose(targetState);

      if (!planner.isNearStairs(basePose.head<2>())) {
        continue;
      }

      const vector3_t supportMidpoint =
          0.5 * (planner.getAnticipatedFootPosition(0, knotTime) + planner.getAnticipatedFootPosition(1, knotTime));
      const scalar_t yaw = basePose(3);
      const Eigen::Vector2d forwardDirection(std::cos(yaw), std::sin(yaw));
      const Eigen::Vector2d lateralDirection(-std::sin(yaw), std::cos(yaw));
      const Eigen::Vector2d horizontalOffset = basePose.head<2>() - supportMidpoint.head<2>();
      const scalar_t forwardLead = horizontalOffset.dot(forwardDirection);
      const scalar_t lateralLead = horizontalOffset.dot(lateralDirection);
      const scalar_t maxLead = std::max(planner.getMaxBaseLead(), 1e-6);

      const scalar_t velocityScale =
          std::clamp(2.0 * (maxLead - std::max(forwardLead, 0.0)) / maxLead, 0.0, 1.0);
      targetState(velStart) *= velocityScale;
      targetState(velStart + 1) *= velocityScale;

      basePose.head<2>() =
          supportMidpoint.head<2>() +
          std::clamp(forwardLead, -maxLead, maxLead) * forwardDirection +
          std::clamp(lateralLead, -maxLead, maxLead) * lateralDirection;
      basePose(2) =
          supportMidpoint(2) + std::min(basePose(2), planner.getMaxBaseHeightAboveSupport());
      targetState(velStart + 2) = planner.getAnticipatedSupportVelocity(knotTime)(2);
      basePose(4) = 0.0;
      basePose(5) = 0.0;
      mpcRobotModelPtr_->setBasePose(targetState, basePose);
    }

    feet_array_t<scalar_array_t> liftOffHeightSequence;
    feet_array_t<scalar_array_t> touchDownHeightSequence;
    planner.getHeightSequences(modeSchedule, liftOffHeightSequence, touchDownHeightSequence);
    swingTrajectoryPtr_->update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, swingHeights);
  } else {
    scalar_t terrainHeight = adaptToCurrentGroundHeight(targetTrajectories, initState, initMode);
    if (useTerrainHeightEstimate_) {
      feet_array_t<scalar_array_t> liftOffHeightSequence;
      feet_array_t<scalar_array_t> touchDownHeightSequence;
      contactHeightSequences(modeSchedule, contactGroundHeights_, swingTrajectoryPtr_->getConfig().touchDownHeightOffset,
                             liftOffHeightSequence, touchDownHeightSequence);
      auto perceivedSwingHeights = swingHeights;
      if (terrainPerceptionSettings_.enabled) {
        applyPerceivedTerrain(initTime, finalTime, initState, modeSchedule, targetTrajectories,
                              liftOffHeightSequence, touchDownHeightSequence, perceivedSwingHeights);
      }
      swingTrajectoryPtr_->update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, perceivedSwingHeights);
    } else {
      swingTrajectoryPtr_->update(modeSchedule, terrainHeight, swingHeights);
    }
  }

  modeSchedule_ = modeSchedule;

  // Recompute the flat-ground capture-point footholds from the state this solve
  // starts at, so the swing target reflects the CURRENT lateral velocity rather
  // than a fixed nominal step.
  updateCaptureFootholds(initTime, initState);
}

vector4_t SwitchedModelReferenceManager::perceivedPlane(size_t foot, scalar_t time) const {
  const auto upper = std::upper_bound(perceivedPlaneTimes_.begin(), perceivedPlaneTimes_.end(), time);
  const size_t index = upper == perceivedPlaneTimes_.begin() ? 0 : static_cast<size_t>(upper - perceivedPlaneTimes_.begin() - 1);
  return perceivedPlanes_[foot][index];
}

void SwitchedModelReferenceManager::applyPerceivedTerrain(
    scalar_t initTime, scalar_t finalTime, const vector_t& initState, const ModeSchedule& schedule,
    TargetTrajectories& targets, feet_array_t<scalar_array_t>& liftOff,
    feet_array_t<scalar_array_t>& touchDown, scalar_array_t& swingHeights) {
  const auto& settings = terrainPerceptionSettings_;
  const auto& terrain = perceivedTerrain_.get();
  const auto feet = computeFeetPositions(initState);
  const vector2_t velocity = mpcRobotModelPtr_->getBaseComLinearVelocity(targets.getDesiredState(initTime)).head<2>();
  const auto stopHorizontalReference = [&] {
    const size_t start = mpcRobotModelPtr_->getBaseComVelocityStartindex();
    const auto base = mpcRobotModelPtr_->getBasePose(initState);
    for (auto& x : targets.stateTrajectory) {
      x.segment<2>(start).setZero();
      auto pose = mpcRobotModelPtr_->getBasePose(x);
      pose.head<2>() = base.head<2>();
      mpcRobotModelPtr_->setBasePose(x, pose);
    }
  };
  if (!terrain || !terrain->fresh(initTime, settings.timeout)) {
    stopHorizontalReference();
    return;
  }
  // Unknown is not a flat floor: stop forward intent when either wheel's preview leaves known terrain.
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    const vector2_t from = feet[foot].head<2>();
    const vector2_t to = from + settings.previewTime * velocity;
    const auto startSurface = terrain->sample(from);
    const auto endSurface = terrain->sample(to);
    const auto maximum = terrain->maximumAlong(from, to);
    if (!startSurface || !endSurface || !maximum ||
        *maximum - startSurface->height > settings.maxStepHeight ||
        startSurface->height - endSurface->height > settings.maxStepHeight) {
      stopHorizontalReference();
      return;
    }
  }
  const size_t phases = schedule.modeSequence.size();
  if (swingHeights.empty()) swingHeights.assign(phases, -1.0);
  const auto& swingConfig = swingTrajectoryPtr_->getConfig();
  // Maintain the proprioceptive support datum; use perception for relative future terrain, not to reset the KF.
  double datum = 0.0;
  size_t anchors = 0;
  const auto currentFlags = schedule.modeAtTime(initTime);
  const auto flags = modeNumber2StanceLeg(currentFlags);
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    const auto surface = terrain->sample(feet[foot].head<2>());
    if (flags[foot] && surface) { datum += contactGroundHeights_[foot] - surface->height; ++anchors; }
  }
  if (anchors) datum /= static_cast<double>(anchors);
  datum = std::clamp(datum, -0.10, 0.10);
  perceivedPlaneTimes_.clear();
  for (double time = initTime; time < finalTime + 0.025; time += 0.025) perceivedPlaneTimes_.push_back(time);
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    // Split-height supports must not pull each other toward their mean map error.
    const auto currentSurface = terrain->sample(feet[foot].head<2>());
    const double footDatum = flags[foot] && currentSurface ?
        std::clamp(contactGroundHeights_[foot] - currentSurface->height, -0.10, 0.10) : datum;
    perceivedPlanes_[foot].clear();
    for (double time : perceivedPlaneTimes_) {
      const vector2_t xy = feet[foot].head<2>() + velocity * (time - initTime);
      auto surface = terrain->sample(xy);
      vector3_t normal = vector3_t::UnitZ();
      double height = contactGroundHeights_[foot];
      if (surface) {
        height = surface->height + footDatum;
        if (surface->normal.z() >= std::cos(settings.maxNormalTilt)) normal = surface->normal;
      }
      vector4_t plane;
      plane.head<3>() = normal;
      plane(3) = normal.dot(vector3_t(xy.x(), xy.y(), height));
      perceivedPlanes_[foot].push_back(plane);
    }
    double ground = contactGroundHeights_[foot];
    for (size_t p = 0; p < phases; ++p) {
      if (modeNumber2StanceLeg(schedule.modeSequence[p])[foot]) {
        liftOff[foot][p] = ground;
        continue;
      }
      const size_t start = p;
      while (p + 1 < phases && !modeNumber2StanceLeg(schedule.modeSequence[p+1])[foot]) ++p;
      const double takeoff = start == 0 ? initTime : schedule.eventTimes[start-1];
      const double touchdown = p < schedule.eventTimes.size() ? schedule.eventTimes[p] : finalTime;
      if (touchdown <= initTime) continue;  // past modes are history, not new touchdown predictions
      const vector2_t from = feet[foot].head<2>() + velocity * std::max(0.0, takeoff - initTime);
      const vector2_t to = feet[foot].head<2>() + velocity * std::max(0.0, touchdown - initTime);
      const auto surface = terrain->sample(to);
      const auto maximum = terrain->maximumAlong(from, to);
      double landing = ground;
      if (surface && maximum && std::abs(surface->height + footDatum - ground) <= settings.maxStepHeight) {
        landing = surface->height + footDatum;
        const double scaling = std::min(1.0, (touchdown - takeoff) / swingConfig.swingTimeScale);
        const double clearance = std::max(0.0, *maximum + footDatum + settings.clearance - std::max(ground, landing));
        const double original = swingHeights[start] < 0.0 ? swingConfig.swingHeight : swingHeights[start];
        swingHeights[start] = std::max(original, clearance / std::max(scaling, 0.1));
      }
      // Commit at lift-off: map noise or a moving preview must not reshape a spline already in progress.
      if (takeoff <= initTime) {
        auto& swing = perceivedSwings_[foot];
        if (std::abs(swing.start - takeoff) > 1e-6) {
          swing = {takeoff, ground, landing, swingHeights[start]};
        }
        ground = swing.liftOff;
        landing = swing.landing;
        swingHeights[start] = swing.height;
      }
      for (size_t k = start; k <= p; ++k) {
        liftOff[foot][k] = ground;
        touchDown[foot][k] = landing + swingConfig.touchDownHeightOffset;
      }
      ground = landing;
    }
  }
  perceivedTerrainActive_ = true;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void SwitchedModelReferenceManager::updateCaptureFootholds(scalar_t initTime, const vector_t& initState) {
  captureFootholdValid_ = {false, false};
  if (!captureFootPlacement_.enabled) {
    return;
  }

  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();
  const vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(initState);
  pinocchio::centerOfMass(model, data, q, false);

  const vector2_t com = data.com[0].head<2>();
  const scalar_t comHeight = std::max(data.com[0](2), 0.1);
  // Pelvis velocity approximates CoM velocity for the capture-point target.
  const vector2_t comVelocity = mpcRobotModelPtr_->getBaseComLinearVelocity(initState).head<2>();

  // omega = sqrt(g / z_com); the capture point is com + v/omega, i.e. where the
  // CoM would come to rest if the foot were placed there.
  const scalar_t omega = std::sqrt(9.81 / comHeight);
  const vector2_t capturePoint = com + comVelocity / omega;

  const vector6_t basePose = mpcRobotModelPtr_->getBasePose(initState);
  const scalar_t yaw = basePose(3);
  const vector2_t lateralDirection(-std::sin(yaw), std::cos(yaw));
  const vector2_t forwardDirection(std::cos(yaw), std::sin(yaw));

  // Use the schedule this solve was built on, the same one the event times below come from.
  const contact_flag_t contactFlags = modeNumber2StanceLeg(modeSchedule_.modeAtTime(initTime));
  const scalar_t halfWidth = 0.5 * captureFootPlacement_.stepWidth;
  const feet_array_t<vector3_t> feetPositions = computeFeetPositions(initState);

  // Time remaining until the next contact switch, i.e. until the swinging foot
  // lands. The DCM diverges from the stance foot as exp(omega * t), so a
  // correction built from the CURRENT capture point is systematically too small
  // by that factor - which shows up as a roll that still grows, only slower.
  // Propagating the DCM to touchdown is what makes the placement deadbeat.
  scalar_t timeToTouchdown = 0.0;
  {
    const auto& eventTimes = modeSchedule_.eventTimes;
    const auto it = std::upper_bound(eventTimes.begin(), eventTimes.end(), initTime);
    if (it != eventTimes.end()) {
      timeToTouchdown = std::max(*it - initTime, 0.0);
    }
    timeToTouchdown = std::min(timeToTouchdown, 1.0);  // guard against a stale schedule
  }

  // Step period, from the spacing of the scheduled contact switches. Used for the
  // feedforward step length below; a walking robot must land its foot AHEAD of
  // the body, which the capture point on its own never asks for.
  scalar_t stepPeriod = 0.0;
  {
    const auto& eventTimes = modeSchedule_.eventTimes;
    const auto it = std::upper_bound(eventTimes.begin(), eventTimes.end(), initTime);
    if (it != eventTimes.end() && std::next(it) != eventTimes.end()) {
      stepPeriod = std::clamp(*std::next(it) - *it, 0.0, 2.0);
    } else if (it != eventTimes.end() && it != eventTimes.begin()) {
      stepPeriod = std::clamp(*it - *std::prev(it), 0.0, 2.0);
    }
  }
  // Bound the DCM extrapolation separately: exp() of a long horizon turns a small
  // velocity error into an unreachable foothold, and the clamp below would then
  // saturate every step and destroy the feedback. Measured: a 0.4 s horizon is
  // worse than none at all.
  // Each airborne foot's own touchdown and the stance that follows it. The next
  // event is not this foot's touchdown once both feet can be airborne (running
  // flight), where it would aim the foot that just lifted off at the other
  // foot's landing time. Walking gaits give the same time as the next event.
  const auto& eventTimes = modeSchedule_.eventTimes;
  const auto& modeSequence = modeSchedule_.modeSequence;
  const auto firstEvent = static_cast<size_t>(
      std::upper_bound(eventTimes.begin(), eventTimes.end(), initTime) - eventTimes.begin());
  const auto footSchedule = [&](size_t foot, scalar_t& touchdown, scalar_t& stanceDuration) {
    for (size_t k = firstEvent; k < eventTimes.size() && k + 1 < modeSequence.size(); ++k) {
      if (modeNumber2StanceLeg(modeSequence[k + 1])[foot]) {
        touchdown = eventTimes[k];
        for (size_t j = k + 1; j < eventTimes.size() && j + 1 < modeSequence.size(); ++j) {
          if (!modeNumber2StanceLeg(modeSequence[j + 1])[foot]) {
            stanceDuration = eventTimes[j] - eventTimes[k];
            break;
          }
        }
        return true;
      }
    }
    return false;
  };

  for (size_t foot = 0; foot < captureFoothold_.size(); ++foot) {
    if (contactFlags[foot]) {
      continue;  // a foot already on the ground is not being placed
    }
    // Foot 0 is the left foot, so it sits on the positive lateral side.
    const scalar_t side = (foot == 0) ? 1.0 : -1.0;

    scalar_t footTouchdown = initTime + timeToTouchdown;
    scalar_t stanceDuration = 0.0;
    footSchedule(foot, footTouchdown, stanceDuration);
    const scalar_t footTimeToTouchdown = std::clamp(footTouchdown - initTime, 0.0, 1.0);
    const scalar_t dcmHorizon = std::min(footTimeToTouchdown, captureFootPlacement_.projectionHorizon);

    // The nominal foothold has to sit under where the BASE WILL BE when the foot
    // lands, not under where it is now. Using the current base position biases
    // every foothold backwards by v * timeToTouchdown - about 0.08 m at 0.2 m/s
    // over a 0.4 s swing - so the robot is perpetually stepping short and pitches
    // forward, and the error grows with speed. That matches the measured failure:
    // pitch creeping up through a walk and diverging sooner the faster it goes.
    const vector2_t baseAtTouchdown = basePose.head<2>() + comVelocity * footTimeToTouchdown;

    // Feedforward step length: the foot has to land ahead of the base so the body
    // can pass over it, which the capture point (a stopping placement) never
    // asks for. See CaptureFootPlacementSettings::stepLengthGain and stanceTimeGain.
    const vector2_t stepAhead =
        (captureFootPlacement_.stepLengthGain * stepPeriod + captureFootPlacement_.stanceTimeGain * stanceDuration) *
        comVelocity;

    // Centre the SUPPORT POLYGON under the base, not the ankle. The ankle is the
    // contact frame, but the sole extends 0.125 m ahead of it and only 0.055 m
    // behind, so putting the ankle under the base gives a forward-travelling CoM
    // 0.125 m of margin and a backward-travelling one 0.055 m. See
    // CaptureFootPlacementSettings::footCenterOffset - that asymmetry accounted
    // for every fall observed with foot placement enabled.
    const vector2_t nominal = baseAtTouchdown + stepAhead -
                              captureFootPlacement_.footCenterOffset * forwardDirection +
                              side * halfWidth * lateralDirection;

    // Propagate the capture point about the supporting foot to the moment this
    // foot lands: xi_td = p_stance + (xi_now - p_stance) * exp(omega * dt).
    const size_t stanceFoot = 1 - foot;
    const vector2_t stancePosition = feetPositions[stanceFoot].head<2>();
    const scalar_t growth = std::exp(omega * dcmHorizon);
    const vector2_t capturePointAtTouchdown =
        stancePosition + (capturePoint - stancePosition) * growth;

    // The correction is what turns a fixed step into feedback: how far the
    // predicted capture point sits from where the base will be when the foot
    // lands. Measured against the same predicted base as the nominal, so the two
    // do not double-count the forward travel.
    // Clamped so a transient cannot command a step the leg cannot reach.
    vector2_t correction =
        captureFootPlacement_.gain * (capturePointAtTouchdown - baseAtTouchdown);
    const scalar_t limit = captureFootPlacement_.maxAdjustment;
    correction.x() = std::clamp(correction.x(), -limit, limit);
    correction.y() = std::clamp(correction.y(), -limit, limit);

    captureFoothold_[foot].head<2>() = nominal + correction;
    captureFoothold_[foot](2) = 0.0;  // flat ground
    captureFootholdValid_[foot] = true;
    captureFootholdTouchdownTime_[foot] = footTouchdown;
  }
}

feet_array_t<vector3_t> SwitchedModelReferenceManager::computeFeetPositions(const vector_t& initState) {
  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();
  const vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(initState);
  pinocchio::forwardKinematics(model, data, q);

  feet_array_t<vector3_t> feetPositions;
  const auto& contactNames = mpcRobotModelPtr_->modelSettings.contactNames;
  for (size_t foot = 0; foot < feetPositions.size(); ++foot) {
    const auto frameId = model.getFrameId(contactNames[foot]);
    feetPositions[foot] = pinocchio::updateFramePlacement(model, data, frameId).translation();
  }
  return feetPositions;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

bool SwitchedModelReferenceManager::getSwingFootholdReference(size_t foot,
                                                              scalar_t time,
                                                              vector3_t& positionReference,
                                                              scalar_t& trackingWeight) const {
  // Terrain-aware plans win: they encode real geometry, whereas the capture-point
  // foothold below assumes flat ground.
  const auto& stairPlanForFoothold = stairClimbingPlan_.get();
  if (!stairPlanForFoothold && !isTerrainWalkActive() && captureFootPlacement_.enabled &&
      foot < captureFootholdValid_.size() && captureFootholdValid_[foot] &&
      (!captureFootPlacement_.currentSwingOnly || time <= captureFootholdTouchdownTime_[foot])) {
    positionReference = captureFoothold_[foot];
    trackingWeight = captureFootPlacement_.trackingWeight;
    return true;
  }

  const auto& stairPlan = stairClimbingPlan_.get();
  if (stairPlan && stairPlan->getSwingFootReference(foot, time, positionReference)) {
    trackingWeight = stairPlan->getFootholdTrackingWeight();
    return true;
  }
  if (isTerrainWalkActive() && terrainFootholdPlannerPtr_->getSwingFootReference(foot, time, positionReference)) {
    // Reach-scaled tracking weight: a foothold that is far ahead (an up-step the
    // foot cannot reach yet) gets a WEAK weight so the swing foot emerges from
    // base motion and the base keeps advancing (strong tracking of a far
    // foothold pins the feet and stalls the robot at the riser). As the base
    // approaches and the swing reach shrinks, the weight ramps to full so the
    // foot commits precisely onto the tread.
    scalar_t weight = terrainFootholdPlannerPtr_->getFootholdTrackingWeight();
    for (const auto& fs : terrainFootholdPlannerPtr_->getFootsteps()[foot]) {
      if (time >= fs.liftOffTime && time <= fs.touchDownTime) {
        const scalar_t reach = (fs.touchDownPosition.head<2>() - fs.liftOffPosition.head<2>()).norm();
        constexpr scalar_t commitReach = 0.20;  // reach at/below which the foot can commit -> full weight
        constexpr scalar_t farReach = 0.34;      // reach at/above which the foot cannot reach -> min weight
        constexpr scalar_t minScale = 0.05;
        weight *= std::clamp((farReach - reach) / (farReach - commitReach), minScale, 1.0);
        break;
      }
    }
    trackingWeight = weight;
    return true;
  }
  return false;
}

}  // namespace ocs2::humanoid
