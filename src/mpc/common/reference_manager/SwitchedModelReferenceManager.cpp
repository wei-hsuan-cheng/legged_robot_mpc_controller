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

#include <algorithm>
#include <iostream>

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
  if (stepPlanning_ && useTerrainHeightEstimate_) {
    // Terrain-timed steps: the base rides on the stance tires' ground as it is now (not the rate-limited estimate,
    // which lags a step's rise) and moves ahead of the planned steps (TerrainStepPlanner::baseLift).
    scalar_t ground = 0.0;
    for (const scalar_t h : contactGroundHeights_) ground += h;
    ground /= static_cast<scalar_t>(N_CONTACTS);
    const scalar_t lift = TerrainStepPlanner::baseLift(plannedSteps_, time, plannedStepsTime_);
    mpcRobotModelPtr_->adaptBasePoseHeight(xNominal, ground - previousGroundHeightEstimate_ + lift);
  }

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

void SwitchedModelReferenceManager::applyPerceivedTerrain(
    scalar_t initTime, scalar_t finalTime, const vector_t& initState, const ModeSchedule& schedule,
    TargetTrajectories& targets, feet_array_t<scalar_array_t>& liftOff,
    feet_array_t<scalar_array_t>& touchDown, scalar_array_t& swingHeights) {
  // Swing references only: where each future swing lands and how high it lifts. Without a fresh map, or where the
  // map does not cover a swing, the proprioceptive references stay.
  const auto& settings = terrainPerceptionSettings_;
  const auto& terrain = perceivedTerrain_.get();
  for (auto& footholds : perceivedFootholds_) footholds.clear();
  // A planned step's tire stands at its landing until the pair's second step (one of the other tire that waited from
  // this lift-off) has landed, plus plannedHoldTime_, and not past its own next lift-off.
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    const auto& swing = perceivedSwings_[foot];
    holdEnd_[foot] = -1e30;
    if (!swing.planned) continue;
    scalar_t end = swing.touchdown + plannedHoldTime_;
    for (const auto& step : plannedSteps_) {
      if (step.foot != static_cast<int>(foot) && std::abs(step.waitFrom - swing.start) < 2e-3) {
        end = std::max(end, step.touchDown + plannedHoldTime_);
      }
    }
    for (size_t k = 0; k + 1 < schedule.modeSequence.size() && k < schedule.eventTimes.size(); ++k) {
      if (schedule.eventTimes[k] > swing.touchdown + 1e-3 && modeNumber2StanceLeg(schedule.modeSequence[k])[foot] &&
          !modeNumber2StanceLeg(schedule.modeSequence[k + 1])[foot]) {
        end = std::min(end, schedule.eventTimes[k]);
        break;
      }
    }
    holdEnd_[foot] = end;
    if (end > initTime && std::abs(holdLogged_[foot] - swing.touchdown) > 1e-6) {
      holdLogged_[foot] = swing.touchdown;
      std::cout << "[TerrainStep] t=" << initTime << " " << (foot == 0 ? "left" : "right") << " hold from "
                << swing.touchdown << " to " << end << " at " << swing.foothold.transpose() << ", weight "
                << plannedHoldWeight_ << std::endl;
    }
  }
  if (!terrain || !terrain->fresh(initTime, settings.timeout)) return;
  const auto feet = computeFeetPositions(initState);
  const vector2_t velocity = mpcRobotModelPtr_->getBaseComLinearVelocity(targets.getDesiredState(initTime)).head<2>();
  const size_t phases = schedule.modeSequence.size();
  if (swingHeights.empty()) swingHeights.assign(phases, -1.0);
  const auto& swingConfig = swingTrajectoryPtr_->getConfig();
  // The map's heights are relative: a standing tire's map ground is tied to its proprioceptive ground height.
  // Tires rest on the highest mapped point under their circle, at a step its corner.
  const auto flags = modeNumber2StanceLeg(schedule.modeAtTime(initTime));
  const scalar_t yaw = mpcRobotModelPtr_->getBaseOrientationEulerZYX(initState)(0);
  const vector2_t heading(std::cos(yaw), std::sin(yaw));
  feet_array_t<double> footDatum{};
  double datum = 0.0;
  double worst = 0.0;
  size_t anchors = 0;
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    const auto contact = terrain->tireContactHeight(feet[foot].head<2>(), heading, contactGroundOffset_);
    if (flags[foot] && contact) {
      const double offset = contactGroundHeights_[foot] - *contact;
      if (std::abs(offset) > std::abs(worst)) worst = offset;
      footDatum[foot] = std::clamp(offset, -0.10, 0.10);
      datum += footDatum[foot];
      ++anchors;
    }
  }
  if (anchors == 0) return;
  // With aligned odometry a stance tire's datum is map noise (p95 about 1 cm over the gauntlet). A tire spinning
  // against a riser slides the odometry, and the map with it, under the tires: then the map's steps are not where it
  // shows them, and new swings keep the proprioceptive references until the tires stand on consistent ground.
  if (settings.consistency > 0.0 && std::abs(worst) > settings.consistency) {
    if (!std::isfinite(inconsistentSince_)) inconsistentSince_ = initTime;
    if (initTime - inconsistentSince_ >= settings.consistencyTime) {
      if (initTime >= distrustUntil_.load()) {
        std::cout << "[TerrainPerception] t=" << initTime << " map " << worst
                  << " m off the stance tire's ground: proprioceptive swings" << std::endl;
      }
      distrustUntil_.store(initTime + settings.consistencyHold);
    }
  } else {
    inconsistentSince_ = std::numeric_limits<scalar_t>::quiet_NaN();
  }
  const bool trusted = initTime >= distrustUntil_.load();
  datum /= static_cast<double>(anchors);
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    if (!flags[foot]) footDatum[foot] = datum;
  }
  const double reach = 0.5 * contactGroundOffset_;  // half a wheel radius past the touchdown point
  // A tire rests on a corner when its circle meets the map higher than the cell below its center: a step up less
  // than a radius ahead, or a drop just behind. It slides off or must climb a step the contact model does not know.
  // Unknown ground is no reason to move a touchdown, nor a place to move it to.
  enum class Rest { Unknown, Flat, Corner };
  const auto restAt = [&](const vector2_t& p, const vector2_t& along) {
    const auto contact = terrain->tireContactHeight(p, along, contactGroundOffset_);
    const auto below = terrain->cell(p);
    if (!contact || !below) return Rest::Unknown;
    return *contact - below->height <= settings.cornerTolerance ? Rest::Flat : Rest::Corner;
  };
  const auto around = [&](const vector2_t& p, const vector2_t& along, Rest rest) {  // any of the three is rest
    for (const double offset : {-settings.footholdMargin, 0.0, settings.footholdMargin}) {
      if (restAt(p + offset * along, along) == rest) return true;
    }
    return false;
  };
  const auto flatAround = [&](const vector2_t& p, const vector2_t& along) {
    return !around(p, along, Rest::Corner) && !around(p, along, Rest::Unknown);
  };
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    double ground = contactGroundHeights_[foot];
    for (size_t p = 0; p < phases; ++p) {
      if (modeNumber2StanceLeg(schedule.modeSequence[p])[foot]) continue;
      const size_t start = p;
      while (p + 1 < phases && !modeNumber2StanceLeg(schedule.modeSequence[p+1])[foot]) ++p;
      const double takeoff = start == 0 ? initTime : schedule.eventTimes[start-1];
      const double touchdown = p < schedule.eventTimes.size() ? schedule.eventTimes[p] : finalTime;
      if (touchdown <= initTime) continue;  // past modes are history, not new touchdown predictions
      // an untrusted map plans no swing; one already latched in flight keeps its references
      if (!trusted && !(takeoff <= initTime && std::abs(perceivedSwings_[foot].start - takeoff) <= 1e-6)) break;
      double landing = touchDown[foot][start] - swingConfig.touchDownHeightOffset;
      double height = swingHeights[start];
      // a terrain-timed step (TerrainStepPlanner) lands where it was planned
      const auto planned = std::find_if(plannedSteps_.begin(), plannedSteps_.end(), [&](const auto& step) {
        return step.foot == static_cast<int>(foot) && std::abs(step.liftOff - takeoff) < 2e-3 &&
               std::abs(step.touchDown - touchdown) < 2e-3;
      });
      const bool isPlanned = planned != plannedSteps_.end();
      const vector2_t from = isPlanned ? planned->from
                                       : vector2_t(feet[foot].head<2>() + velocity * std::max(0.0, takeoff - initTime));
      const vector2_t to = isPlanned ? planned->to
                                     : vector2_t(feet[foot].head<2>() + velocity * std::max(0.0, touchdown - initTime));
      const vector2_t ahead = (to - from).norm() > 1e-6 ? vector2_t((to - from).normalized()) : vector2_t::Zero();
      // the touchdown: as predicted, or the nearest point ahead along the path where the tire sits flat (behind only
      // if there is none): moved back from a riser the tire is parked against it, and the next stance rolls into it
      const vector2_t along = (to - from).norm() > 1e-6 ? ahead : heading;
      vector2_t foothold = to;
      bool moved = isPlanned;
      if (!isPlanned && settings.footholdShift > 0.0 && around(to, along, Rest::Corner)) {
        for (const double sign : {1.0, -1.0}) {
          for (double shift = terrain->resolution; shift <= settings.footholdShift + 1e-9 && !moved;
               shift += terrain->resolution) {
            if (flatAround(to + sign * shift * along, along)) {
              foothold = to + sign * shift * along;
              moved = true;
            }
          }
        }
      }
      const auto contact = terrain->tireContactHeight(foothold, along, contactGroundOffset_);
      const auto maximum = terrain->maximumAlong(from, foothold + reach * ahead);
      const double scaling = std::min(1.0, (touchdown - takeoff) / swingConfig.swingTimeScale);
      if (isPlanned && contact) {
        // a planned step's apex and landing were optimized on the map: no other limits
        landing = *contact + footDatum[foot];
        height = planned->apex / std::max(scaling, 0.1);
      } else if (contact && maximum && std::abs(*contact + footDatum[foot] - ground) <= settings.maxStepHeight) {
        landing = *contact + footDatum[foot];
        // step higher or lower: the apex clears the highest sensed point of the path, within the configured range
        const double rise = *maximum + footDatum[foot] + settings.clearance - std::max(ground, landing);
        height = std::clamp(rise / std::max(scaling, 0.1), settings.minSwingHeight, settings.maxSwingHeight);
      }
      // Commit at lift-off: map noise or a moving preview must not reshape a spline already in progress.
      if (takeoff <= initTime) {
        auto& swing = perceivedSwings_[foot];
        if (std::abs(swing.start - takeoff) > 1e-6) {
          swing = {takeoff, ground, landing, height, foothold, moved, feet[foot].head<2>(), isPlanned,
                   isPlanned ? planned->xyStart : 0.1, isPlanned ? planned->xyEnd : 0.75, touchdown};
          if (stepPlanning_) {
            std::cout << "[TerrainStep] t=" << initTime << " " << (foot == 0 ? "left" : "right") << " swing "
                      << takeoff << " -> " << touchdown << (isPlanned ? " planned" : " not planned") << std::endl;
          }
          if (moved && !isPlanned) {
            std::cout << "[TerrainFoothold] t=" << takeoff << " " << (foot == 0 ? "left" : "right")
                      << " touchdown moved " << (foothold - to).dot(along) << " m off a corner, landing " << landing
                      << " m" << std::endl;
          }
        }
        ground = swing.liftOff;
        landing = swing.landing;
        height = swing.height;
        foothold = swing.foothold;
        moved = swing.moved;
      }
      if (moved) {
        const bool committed = takeoff <= initTime;
        perceivedFootholds_[foot].push_back({takeoff, touchdown, vector3_t(foothold.x(), foothold.y(), landing),
                                             committed ? perceivedSwings_[foot].from : from,
                                             committed ? perceivedSwings_[foot].planned : isPlanned,
                                             committed ? perceivedSwings_[foot].xyStart
                                                       : (isPlanned ? planned->xyStart : 0.1),
                                             committed ? perceivedSwings_[foot].xyEnd
                                                       : (isPlanned ? planned->xyEnd : 0.75)});
      }
      swingHeights[start] = height;
      for (size_t k = start; k <= p; ++k) {
        liftOff[foot][k] = ground;
        touchDown[foot][k] = landing + swingConfig.touchDownHeightOffset;
      }
      ground = landing;
      for (size_t k = p + 1; k < phases && modeNumber2StanceLeg(schedule.modeSequence[k])[foot]; ++k) {
        liftOff[foot][k] = ground;
      }
    }
  }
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

bool SwitchedModelReferenceManager::getFootholdRegion(size_t foot, scalar_t time, vector2_t& direction, scalar_t& lo,
                                                      scalar_t& hi) const {
  if (foot >= 2 || !getContactFlags(time)[foot]) return false;
  std::lock_guard<std::mutex> lock(footholdRegionMutex_);
  for (const auto& region : footholdRegions_[foot]) {
    if (time >= region.start && time <= region.end) {
      direction = footholdRegionDirection_;
      lo = region.lo;
      hi = region.hi;
      return true;
    }
  }
  return false;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

bool SwitchedModelReferenceManager::getSwingFootholdReference(size_t foot,
                                                              scalar_t time,
                                                              vector3_t& positionReference,
                                                              scalar_t& trackingWeight) const {
  // A touchdown the perceived map moved off a corner (applyPerceivedTerrain), during its swing.
  if (foot < perceivedFootholds_.size()) {
    for (const auto& foothold : perceivedFootholds_[foot]) {
      if (time >= foothold.start && time <= foothold.end) {
        positionReference = foothold.position;
        trackingWeight = terrainPerceptionSettings_.footholdWeight;
        if (foothold.planned) {
          // a planned step's tire moves along its track in the phases the planner chose (up first, or forward first)
          const scalar_t phase = (time - foothold.start) / std::max(foothold.end - foothold.start, 1e-6);
          const scalar_t a =
              std::clamp((phase - foothold.xyStart) / std::max(foothold.xyEnd - foothold.xyStart, 1e-3), 0.0, 1.0);
          positionReference.head<2>() = foothold.from + a * a * (3.0 - 2.0 * a) * (foothold.position.head<2>() -
                                                                                  foothold.from);
          trackingWeight = plannedStepWeight_;
        }
        return true;
      }
    }
  }
  // A pair's tires stand while the base vaults over one and is caught over the other (TerrainStepPlanner): the second
  // tire at its lift-off point from the first one's lift-off, each landed tire at its landing until the pair is done.
  // Rolling is free in the MPC's model and it does not know the step's edge: without this it rolled a landed tire back
  // off the tread to stand under the base (Grandia et al., T-RO 2023, keep a stance foot on its segmented plane by a
  // constraint; this is the same intent as a reference).
  if (foot < perceivedSwings_.size()) {
    const auto& swing = perceivedSwings_[foot];
    if (plannedHoldWeight_ > 0.0 && swing.planned && time > swing.touchdown && time <= holdEnd_[foot]) {
      positionReference << swing.foothold, swing.landing;
      trackingWeight = plannedHoldWeight_;
      return true;
    }
  }
  for (const auto& step : plannedSteps_) {
    if (plannedHoldWeight_ > 0.0 && step.foot == static_cast<int>(foot) && step.waitFrom <= time &&
        time < step.liftOff) {
      positionReference << step.from, contactGroundHeights_[foot];
      trackingWeight = plannedHoldWeight_;
      return true;
    }
  }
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
