#include <pinocchio/fwd.hpp>

#include "legged_robot_mpc_controller/mpc/common/constraint/StanceWidthConstraint.h"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace ocs2::humanoid {

StanceWidthConstraint::StanceWidthConstraint(scalar_t minWidth, scalar_t maxWidth,
                                             const PinocchioInterface& pinocchioInterface,
                                             const MpcRobotModelBase<ad_scalar_t>& mpcRobotModel,
                                             const ModelSettings& modelSettings)
    : StateConstraintCppAd(ConstraintOrder::Linear),
      minWidth_(minWidth),
      maxWidth_(maxWidth),
      pinocchioInterfaceCppAd_(pinocchioInterface.toCppAd()),
      mpcRobotModelPtr_(mpcRobotModel.clone()),
      contactNames_(modelSettings.contactNames) {
  initialize(mpcRobotModel.getStateDim(), 2, "StanceWidthConstraint", modelSettings.modelFolderCppAd,
             modelSettings.recompileLibrariesCppAd, modelSettings.verboseCppAd);
}

StanceWidthConstraint::StanceWidthConstraint(const StanceWidthConstraint& other)
    : StateConstraintCppAd(other),
      minWidth_(other.minWidth_),
      maxWidth_(other.maxWidth_),
      pinocchioInterfaceCppAd_(other.pinocchioInterfaceCppAd_),
      mpcRobotModelPtr_(other.mpcRobotModelPtr_->clone()),
      contactNames_(other.contactNames_) {}

ad_vector_t StanceWidthConstraint::constraintFunction(ad_scalar_t /*time*/, const ad_vector_t& state,
                                                      const ad_vector_t& parameters) const {
  const auto& model = pinocchioInterfaceCppAd_.getModel();
  auto data = pinocchioInterfaceCppAd_.getData();
  const ad_vector_t q = mpcRobotModelPtr_->getGeneralizedCoordinates(state);
  pinocchio::forwardKinematics(model, data, q);
  const ad_vector3_t left =
      pinocchio::updateFramePlacement(model, data, model.getFrameId(contactNames_[0])).translation();
  const ad_vector3_t right =
      pinocchio::updateFramePlacement(model, data, model.getFrameId(contactNames_[1])).translation();
  const ad_scalar_t yaw = mpcRobotModelPtr_->getBaseOrientationEulerZYX(state)(0);
  const ad_scalar_t width = -sin(yaw) * (left.x() - right.x()) + cos(yaw) * (left.y() - right.y());
  ad_vector_t values(2);
  values << width - parameters[0], parameters[1] - width;
  return values;
}

}  // namespace ocs2::humanoid
