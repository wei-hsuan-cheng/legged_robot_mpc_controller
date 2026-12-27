#include <pinocchio/fwd.hpp>

#include "legged_robot_mpc_controller/mpc/common/constraint/FootholdRegionConstraint.h"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace ocs2::humanoid {

FootholdRegionConstraint::FootholdRegionConstraint(const SwitchedModelReferenceManager& referenceManager,
                                                   const PinocchioInterface& pinocchioInterface,
                                                   const MpcRobotModelBase<ad_scalar_t>& mpcRobotModel,
                                                   const ModelSettings& modelSettings)
    : StateConstraintCppAd(ConstraintOrder::Linear),
      referenceManagerPtr_(&referenceManager),
      pinocchioInterfaceCppAd_(pinocchioInterface.toCppAd()),
      mpcRobotModelPtr_(mpcRobotModel.clone()),
      contactNames_(modelSettings.contactNames) {
  initialize(mpcRobotModel.getStateDim(), 4 * N_CONTACTS, "FootholdRegionConstraint", modelSettings.modelFolderCppAd,
             modelSettings.recompileLibrariesCppAd, modelSettings.verboseCppAd);
}

FootholdRegionConstraint::FootholdRegionConstraint(const FootholdRegionConstraint& other)
    : StateConstraintCppAd(other),
      referenceManagerPtr_(other.referenceManagerPtr_),
      pinocchioInterfaceCppAd_(other.pinocchioInterfaceCppAd_),
      mpcRobotModelPtr_(other.mpcRobotModelPtr_->clone()),
      contactNames_(other.contactNames_) {}

vector_t FootholdRegionConstraint::getParameters(scalar_t time, const PreComputation& /*preComputation*/) const {
  // per tire: u_x, u_y, lo, hi; (0, 0, -1, 1) gives the constant rows (1, 1)
  vector_t parameters(4 * N_CONTACTS);
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    vector2_t direction;
    scalar_t lo = 0.0, hi = 0.0;
    if (referenceManagerPtr_->getFootholdRegion(foot, time, direction, lo, hi)) {
      parameters.segment<4>(4 * foot) << direction, lo, hi;
    } else {
      parameters.segment<4>(4 * foot) << 0.0, 0.0, -1.0, 1.0;
    }
  }
  return parameters;
}

ad_vector_t FootholdRegionConstraint::constraintFunction(ad_scalar_t /*time*/, const ad_vector_t& state,
                                                         const ad_vector_t& parameters) const {
  const auto& model = pinocchioInterfaceCppAd_.getModel();
  auto data = pinocchioInterfaceCppAd_.getData();
  const ad_vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(state);
  pinocchio::forwardKinematics(model, data, q);
  ad_vector_t values(2 * N_CONTACTS);
  for (size_t foot = 0; foot < N_CONTACTS; ++foot) {
    const ad_vector3_t p =
        pinocchio::updateFramePlacement(model, data, model.getFrameId(contactNames_[foot])).translation();
    const ad_scalar_t along = parameters[4 * foot] * p.x() + parameters[4 * foot + 1] * p.y();
    values[2 * foot] = along - parameters[4 * foot + 2];
    values[2 * foot + 1] = parameters[4 * foot + 3] - along;
  }
  return values;
}

}  // namespace ocs2::humanoid
