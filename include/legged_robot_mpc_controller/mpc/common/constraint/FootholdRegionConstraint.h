#pragma once

#include <pinocchio/fwd.hpp>

#include <string>

#include <ocs2_core/constraint/StateConstraintCppAd.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "legged_robot_mpc_controller/mpc/common/model/ModelSettings.h"
#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/model/Types.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/SwitchedModelReferenceManager.h"

namespace ocs2::humanoid {

/**
 * Keeps each stance tire on its tread (Grandia et al., T-RO 2023, Sec. IV-F, Eq. 19: a stance foot stays inside its
 * segmented terrain region, a soft inequality constraint over the legs in contact): h >= 0 with
 *   h = (u . p - lo, hi - u . p)
 * per tire, p the contact frame's position, u the direction of travel and [lo, hi] the tread the step planner gives
 * for that time (SwitchedModelReferenceManager::getFootholdRegion). A tire with no tread, or in swing, gets constant
 * rows h = (1, 1). Use it with a squared hinge penalty (StateSoftConstraint): zero inside, so a rolling tire is free.
 */
class FootholdRegionConstraint final : public StateConstraintCppAd {
 public:
  FootholdRegionConstraint(const SwitchedModelReferenceManager& referenceManager,
                           const PinocchioInterface& pinocchioInterface,
                           const MpcRobotModelBase<ad_scalar_t>& mpcRobotModel, const ModelSettings& modelSettings);
  ~FootholdRegionConstraint() override = default;
  FootholdRegionConstraint* clone() const override { return new FootholdRegionConstraint(*this); }

  size_t getNumConstraints(scalar_t /*time*/) const override { return 2 * N_CONTACTS; }
  vector_t getParameters(scalar_t time, const PreComputation& preComputation) const override;
  ad_vector_t constraintFunction(ad_scalar_t time, const ad_vector_t& state,
                                 const ad_vector_t& parameters) const override;

 private:
  FootholdRegionConstraint(const FootholdRegionConstraint& other);

  const SwitchedModelReferenceManager* referenceManagerPtr_;
  PinocchioInterfaceCppAd pinocchioInterfaceCppAd_;
  std::unique_ptr<MpcRobotModelBase<ad_scalar_t>> mpcRobotModelPtr_;
  std::vector<std::string> contactNames_;
};

}  // namespace ocs2::humanoid
