#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include "legged_robot_mpc_controller/mpc/wb_id/WbIdMpcInterface.h"

#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/penalties/penalties/SquaredHingePenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>

#include <legged_robot_mpc_controller/mpc/common/constraint/FootholdRegionConstraint.h>
#include <legged_robot_mpc_controller/mpc/common/constraint/StanceWidthConstraint.h>
#include <legged_robot_mpc_controller/mpc/common/cost/EndEffectorFootCost.h>
#include <legged_robot_mpc_controller/mpc/common/HumanoidCostConstraintFactory.h>
#include <legged_robot_mpc_controller/mpc/common/HumanoidPreComputation.h>
#include <legged_robot_mpc_controller/mpc/common/cost/EndEffectorKinematicsQuadraticCost.h>
#include <legged_robot_mpc_controller/mpc/common/model/createPinocchioModel.h>

#include "legged_robot_mpc_controller/mpc/wb_id/model/WbIdPinocchioMapping.h"
#include "legged_robot_mpc_controller/mpc/wb_id/constraint/WbIdJointTorqueLimitConstraint.h"
#include "legged_robot_mpc_controller/mpc/wb_id/constraint/WbIdJointVelocityLimitConstraint.h"
#include "legged_robot_mpc_controller/mpc/wb_id/constraint/WbIdRneaConstraintCppAd.h"
#include "legged_robot_mpc_controller/mpc/wb_id/dynamics/WbIdDynamics.h"
#include "legged_robot_mpc_controller/mpc/common/cost/TimeScaledPenalty.h"
#include "legged_robot_mpc_controller/mpc/common/cost/JointTrackingCost.h"

#include <numeric>

namespace ocs2::humanoid {

WbIdMpcInterface::WbIdMpcInterface(Config config, bool setupOCP)
    // Keep WB-ID generated libraries in their existing robot-specific cache folder.
    : modelSettings_(config.modelParams, config.urdfFile, "wb_id_mpc_", config.verbose),
      mpcSettings_(config.mpcSettings),
      sqpSettings_(config.sqpSettings),
      config_(std::move(config)),
      verbose_(config_.verbose) {
  std::ifstream urdfStream(config_.urdfFile);
  if (!urdfStream.good()) {
    throw std::invalid_argument("[WbIdMpcInterface] URDF file not found: " + config_.urdfFile);
  }
  std::cerr << "[WbIdMpcInterface] Loading Pinocchio model from: " << config_.urdfFile << std::endl;

  pinocchioInterfacePtr_ = std::make_unique<PinocchioInterface>(createCustomPinocchioInterface(config_.urdfFile, modelSettings_, false));
  const auto& model = pinocchioInterfacePtr_->getModel();
  if (model.nq != model.nv || static_cast<size_t>(model.nv) != 6 + modelSettings_.mpc_joint_dim) {
    throw std::invalid_argument("[WbIdMpcInterface] expected nq == nv == 6 + " + std::to_string(modelSettings_.mpc_joint_dim) +
                                " (Translation + SphericalZYX base), got nq=" + std::to_string(model.nq) +
                                " nv=" + std::to_string(model.nv));
  }
  for (const auto& contactName : modelSettings_.contactNames) {
    if (model.getFrameId(contactName) >= static_cast<pinocchio::FrameIndex>(model.nframes)) {
      throw std::invalid_argument("[WbIdMpcInterface] contact frame '" + contactName + "' was not found in the Pinocchio model");
    }
  }

  // Like position/velocity bounds, default torque bounds come from the reduced URDF model.
  if (!std::isfinite(config_.torqueScaling) || config_.torqueScaling <= 0.0 || config_.torqueScaling > 1.0 ||
      !std::isfinite(config_.velocityScaling) || config_.velocityScaling <= 0.0 || config_.velocityScaling > 1.0) {
    throw std::invalid_argument("[WbIdMpcInterface] torqueScaling and velocityScaling must satisfy 0 < scaling <= 1");
  }
  const auto nj = static_cast<Eigen::Index>(modelSettings_.mpc_joint_dim);
  if (config_.torqueLimits.size() == 0) {
    config_.torqueLimits = model.effortLimit.tail(nj);
  }
  if (config_.torqueLimits.size() != nj) {
    throw std::invalid_argument("[WbIdMpcInterface] torque limits need one entry per MPC joint");
  }
  config_.torqueLimits *= config_.torqueScaling;
  for (Eigen::Index i = 0; i < nj; ++i) {
    if (!std::isfinite(config_.torqueLimits(i)) || config_.torqueLimits(i) <= 0.0) {
      throw std::invalid_argument("[WbIdMpcInterface] torque limit for '" + modelSettings_.mpcModelJointNames[i] +
                                  "' must be finite and positive; check URDF effort or jointTorqueLimits.limits override");
    }
  }

  mpcRobotModelPtr_ = std::make_unique<WbIdMpcRobotModel<scalar_t>>(modelSettings_);
  mpcRobotModelADPtr_ = std::make_unique<WbIdMpcRobotModel<ad_scalar_t>>(modelSettings_);

  // Gait schedule, swing planner, and motion references.
  std::unique_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner(new SwingTrajectoryPlanner(config_.swingTrajectoryConfig, N_CONTACTS));
  referenceManagerPtr_ = std::make_shared<SwitchedModelReferenceManager>(
      GaitSchedule::createGaitSchedule(config_.initialModeSchedule, config_.defaultModeSequenceTemplate, modelSettings_, verbose_),
      std::move(swingTrajectoryPlanner), *pinocchioInterfacePtr_, *mpcRobotModelPtr_);
  referenceManagerPtr_->setArmSwingSettings(config_.armSwing);
  referenceManagerPtr_->setJumpCosts(config_.jumpCosts);
  referenceManagerPtr_->setCaptureFootPlacementSettings(config_.captureFootPlacement);
  referenceManagerPtr_->setUseTerrainHeightEstimate(config_.useTerrainHeightEstimate, config_.maxTerrainHeightStep);
  // Rolling wheels: the contact frames are the wheel centres, a radius above the ground.
  referenceManagerPtr_->setContactGroundOffset(config_.activateWheelContact ? config_.wheelContactSettings.radius : 0.0);

  if (config_.initialState.size() != static_cast<Eigen::Index>(mpcRobotModelPtr_->getStateDim())) {
    throw std::invalid_argument("[WbIdMpcInterface] initialState size (" + std::to_string(config_.initialState.size()) +
                                ") does not match the MPC state dimension (" + std::to_string(mpcRobotModelPtr_->getStateDim()) + ")");
  }
  initialState_ = config_.initialState;

  if (setupOCP) {
    setupOptimalControlProblem();
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/

void WbIdMpcInterface::setupOptimalControlProblem() {
  HumanoidCostConstraintFactory factory(config_.costConstraintConfig, *referenceManagerPtr_, *pinocchioInterfacePtr_, *mpcRobotModelPtr_,
                                        *mpcRobotModelADPtr_, modelSettings_, verbose_);

  problemPtr_ = std::make_unique<OptimalControlProblem>();

  // Dynamics: a double integrator; the rigid-body dynamics are the RNEA constraint below.
  problemPtr_->dynamicsPtr = std::make_unique<WbIdDynamics>(*mpcRobotModelPtr_);

  // Costs in the whole-body state and input dimensions.
  problemPtr_->costPtr->add("stateInputQuadraticCost", factory.getStateInputQuadraticCost());
  problemPtr_->stateCostPtr->add("baseMotionTrackingCost", factory.getBaseMotionTrackingCost());
  problemPtr_->stateCostPtr->add("jointTrackingCost", factory.getJointTrackingCost());
  problemPtr_->finalCostPtr->add("terminalCost", factory.getTerminalCost());
  problemPtr_->finalCostPtr->add("baseMotionTrackingTerminalCost", factory.getBaseMotionTrackingTerminalCost());
  problemPtr_->finalCostPtr->add("jointTrackingTerminalCost", factory.getJointTrackingTerminalCost());
  if (config_.jumpCosts.activate) {
    // Jump-only joint posture weights (ocs2.costs.jump.jointPositions): JointTrackingCost swaps in those weights
    // during a jump, but the instance above holds only the arm joints, and the legs are tracked by the generic Q.
    // This instance covers every joint with zero weights outside the jump, so during a jump it adds the jump
    // weights to the generic ones; nothing changes outside the jump.
    const size_t joints = mpcRobotModelPtr_->getJointDim();
    std::vector<size_t> all(joints);
    std::iota(all.begin(), all.end(), size_t{0});
    const matrix_t zero = matrix_t::Zero(static_cast<Eigen::Index>(joints), static_cast<Eigen::Index>(joints));
    problemPtr_->stateCostPtr->add("jumpJointTrackingCost", std::make_unique<JointTrackingCost>(
        zero, all, *referenceManagerPtr_, *mpcRobotModelPtr_, /*apply_arm_swing_reference=*/true));
    problemPtr_->finalCostPtr->add("jumpJointTrackingTerminalCost", std::make_unique<JointTrackingCost>(
        zero, all, *referenceManagerPtr_, *mpcRobotModelPtr_, /*apply_arm_swing_reference=*/false));
  }

  if (config_.torsoTiltCost.activate) {
    problemPtr_->costPtr->add("torsoTiltCost", std::make_unique<WbIdTorsoTiltCost>(
        config_.torsoTiltCost, *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, modelSettings_));
  }

  const WbIdPinocchioMappingCppAd pinocchioMappingCppAd(mpcRobotModelPtr_->getGenCoordinatesDim(), mpcRobotModelPtr_->getInputDim());
  for (const TaskSpaceCostConfig& taskSpaceCost : config_.taskSpaceCosts) {
    if (!taskSpaceCost.activate) {
      continue;
    }
    PinocchioEndEffectorKinematicsCppAd eeKinematics(*pinocchioInterfacePtr_, pinocchioMappingCppAd, {taskSpaceCost.linkName},
                                                     mpcRobotModelPtr_->getStateDim(), mpcRobotModelPtr_->getInputDim(),
                                                     taskSpaceCost.linkName, modelSettings_.modelFolderCppAd,
                                                     modelSettings_.recompileLibrariesCppAd, modelSettings_.verboseCppAd);
    problemPtr_->costPtr->add(taskSpaceCost.costName + "_TaskSpaceKinematicsCost",
                              std::make_unique<EndEffectorKinematicsQuadraticCost>(taskSpaceCost.weights, *pinocchioInterfacePtr_,
                                                                                   eeKinematics, *mpcRobotModelADPtr_,
                                                                                   taskSpaceCost.linkName, modelSettings_));
  }

  // State soft constraints.
  if (config_.activateJointPositionLimits) {
    problemPtr_->stateSoftConstraintPtr->add("jointPositionLimits", factory.getJointLimitsConstraint());
  }
  if (config_.activateLegSelfCollision) {
    problemPtr_->stateSoftConstraintPtr->add("FootCollisionSoftConstraint", factory.getFootCollisionConstraint());
  }
  if (config_.armSelfCollision.activate) {
    const WbIdPinocchioMapping mapping(mpcRobotModelPtr_->getGenCoordinatesDim(), mpcRobotModelPtr_->getInputDim());
    problemPtr_->stateSoftConstraintPtr->add(
        "armSelfCollision", std::make_unique<ArmBodyCollisionSoftConstraint>(
            *pinocchioInterfacePtr_, mapping, mpcRobotModelPtr_->getStateDim(), config_.armSelfCollision));
  }
  if (config_.activateFootholdRegions) {
    // each stance tire on its tread (Grandia et al., T-RO 2023, Sec. IV-F). A squared hinge, not their relaxed
    // barrier: a rolling tire moves inside its tread, and a barrier's pull from inside stopped Pineapple 0.6 m short
    // of a riser.
    problemPtr_->stateSoftConstraintPtr->add(
        "footholdRegions",
        std::make_unique<StateSoftConstraint>(
            std::make_unique<FootholdRegionConstraint>(*referenceManagerPtr_, *pinocchioInterfacePtr_,
                                                       *mpcRobotModelADPtr_, modelSettings_),
            std::make_unique<SquaredHingePenalty>(config_.footholdRegionPenaltyConfig)));
  }
  if (config_.activateStanceWidth) {
    // the tires' sideways span: a stepping gait balances with the body, not with ever wider footholds
    problemPtr_->stateSoftConstraintPtr->add(
        "stanceWidth",
        std::make_unique<StateSoftConstraint>(
            std::make_unique<StanceWidthConstraint>(config_.stanceWidthMin, config_.stanceWidthMax,
                                                    *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, modelSettings_),
            std::make_unique<SquaredHingePenalty>(config_.stanceWidthPenaltyConfig)));
  }
  if (config_.activateJointVelocityLimits) {
    std::unique_ptr<PenaltyBase> penalty = std::make_unique<RelaxedBarrierPenalty>(config_.jointVelocityLimitBarrierConfig);
    if (config_.jumpCosts.activate) {
      penalty = std::make_unique<TimeScaledPenalty>(std::move(penalty), [reference = referenceManagerPtr_.get()](scalar_t t) {
        return reference->hasJumpCosts(t) ? reference->getJumpCosts().velocityBarrierScale : 1.0;
      });
    }
    // The URDF velocity limits of the MPC joints, in pinocchio's joint order (= the MPC's).
    const auto nj = static_cast<Eigen::Index>(mpcRobotModelPtr_->getJointDim());
    const vector_t velocityLimits = config_.velocityScaling * pinocchioInterfacePtr_->getModel().velocityLimit.tail(nj);
    problemPtr_->stateSoftConstraintPtr->add(
        "jointVelocityLimits",
        std::make_unique<StateSoftConstraint>(std::make_unique<WbIdJointVelocityLimitConstraint>(*mpcRobotModelPtr_, velocityLimits),
                                              std::move(penalty)));
  }

  // The inverse dynamics: base rows everywhere, joint rows and torque limits in the window.
  torqueWindowPtr_ = std::make_shared<WbIdTorqueWindow>(config_.torqueWindowDuration);
  torqueWindowModulePtr_ = std::make_shared<WbIdTorqueWindowSynchronizedModule>(torqueWindowPtr_);
  if (config_.activateInverseDynamics) {
    problemPtr_->equalityConstraintPtr->add(
        "rneaBaseDynamics", std::make_unique<WbIdRneaConstraintCppAd>(WbIdRneaConstraintCppAd::Rows::Base, *pinocchioInterfacePtr_,
                                                                      *mpcRobotModelADPtr_, modelSettings_));
    problemPtr_->equalityConstraintPtr->add(
        "rneaJointTorques", std::make_unique<WbIdRneaConstraintCppAd>(WbIdRneaConstraintCppAd::Rows::Joint, *pinocchioInterfacePtr_,
                                                                      *mpcRobotModelADPtr_, modelSettings_, torqueWindowPtr_));
  }
  if (config_.activateJointTorqueLimits) {
    std::unique_ptr<PenaltyBase> penalty = std::make_unique<RelaxedBarrierPenalty>(config_.torqueLimitBarrierConfig);
    if (config_.jumpCosts.activate) {
      penalty = std::make_unique<TimeScaledPenalty>(std::move(penalty), [reference = referenceManagerPtr_.get()](scalar_t t) {
        return reference->hasJumpCosts(t) ? reference->getJumpCosts().torqueBarrierScale : 1.0;
      });
    }
    problemPtr_->softConstraintPtr->add(
        "jointTorqueLimits",
        std::make_unique<StateInputSoftConstraint>(
            std::make_unique<WbIdJointTorqueLimitConstraint>(*mpcRobotModelPtr_, config_.torqueLimits, torqueWindowPtr_),
            std::move(penalty)));
  }

  // Contacts.
  if (config_.activateWheelContact && (config_.activateFootMotionEquality || config_.activateContactMomentXY)) {
    throw std::invalid_argument(
        "[WbIdMpcInterface] wheelContact replaces footMotionEquality and contactMomentXY; deactivate both");
  }
  if (config_.activateWheelContact) {
    // One lateral no-slip row shared by the wheels in contact (see WbIdWheelContactConstraintCppAd).
    problemPtr_->equalityConstraintPtr->add(
        "wheelLateralNoSlip",
        std::make_unique<WbIdWheelContactConstraintCppAd>(WbIdWheelContactConstraintCppAd::Type::Lateral, *referenceManagerPtr_,
                                                          *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, 0,
                                                          config_.wheelContactSettings, modelSettings_));
  }
  for (size_t i = 0; i < N_CONTACTS; i++) {
    const std::string& footName = modelSettings_.contactNames[i];

    if (config_.activateFrictionCone) {
      problemPtr_->softConstraintPtr->add(footName + "_frictionForceCone", factory.getFrictionForceConeConstraint(i));
    }
    if (config_.activateContactMomentXY) {
      problemPtr_->softConstraintPtr->add(footName + "_contactMomentXY",
                                          factory.getContactMomentXYConstraint(i, footName + "_contact_moment_XY_constraint"));
    }
    if (config_.activateSwingFootZeroWrench) {
      problemPtr_->equalityConstraintPtr->add(footName + "_zeroWrench", factory.getZeroWrenchConstraint(i));
    }
    if (config_.activateWheelContact) {
      problemPtr_->equalityConstraintPtr->add(
          footName + "_wheelRolling",
          std::make_unique<WbIdWheelContactConstraintCppAd>(WbIdWheelContactConstraintCppAd::Type::Rolling, *referenceManagerPtr_,
                                                            *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, i,
                                                            config_.wheelContactSettings, modelSettings_));
      problemPtr_->equalityConstraintPtr->add(
          footName + "_wheelSwingVertical",
          std::make_unique<WbIdWheelContactConstraintCppAd>(WbIdWheelContactConstraintCppAd::Type::SwingVertical,
                                                            *referenceManagerPtr_, *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, i,
                                                            config_.wheelContactSettings, modelSettings_));
    }
    if (config_.activateFootMotionEquality) {
      problemPtr_->equalityConstraintPtr->add(
          footName + "_stanceAcceleration",
          std::make_unique<WbIdFootAccelerationConstraintCppAd>(WbIdFootAccelerationConstraintCppAd::Type::Stance, *referenceManagerPtr_,
                                                                *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, i,
                                                                config_.footAccelerationGains, modelSettings_));
      problemPtr_->equalityConstraintPtr->add(
          footName + "_swingVerticalAcceleration",
          std::make_unique<WbIdFootAccelerationConstraintCppAd>(WbIdFootAccelerationConstraintCppAd::Type::SwingVertical,
                                                                *referenceManagerPtr_, *pinocchioInterfacePtr_, *mpcRobotModelADPtr_, i,
                                                                config_.footAccelerationGains, modelSettings_));
    }

    // The shared foot cost is model agnostic (q, v through the robot model).
    if (config_.activateTaskSpaceFootCost) {
      const std::string footTrackingCostName = footName + "_TaskSpaceKinematicsCost";
      problemPtr_->costPtr->add(footTrackingCostName, std::make_unique<EndEffectorFootCost>(
                                                          *referenceManagerPtr_, config_.taskSpaceFootCostWeights, *pinocchioInterfacePtr_,
                                                          *mpcRobotModelADPtr_, i, footTrackingCostName, modelSettings_));
    }
    if (config_.activateLegTorqueCost) {
      problemPtr_->costPtr->add(footName + "_ExternalTorqueQuadraticCost", factory.getExternalTorqueQuadraticCost(i));
    }
  }

  problemPtr_->preComputationPtr =
      std::make_unique<HumanoidPreComputation>(*pinocchioInterfacePtr_, *referenceManagerPtr_->getSwingTrajectoryPlanner(), *mpcRobotModelPtr_);

  initializerPtr_ = std::make_unique<WbIdInitializer>(*pinocchioInterfacePtr_, *referenceManagerPtr_, *mpcRobotModelPtr_,
      config_.activateWheelContact ? config_.wheelContactSettings.radius : 0.0, config_.wheelContactSettings.axleAxis);
}

}  // namespace ocs2::humanoid
