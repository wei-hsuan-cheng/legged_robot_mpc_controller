#pragma once

#include <pinocchio/fwd.hpp>

#include <string>

#include <ocs2_core/constraint/StateConstraintCppAd.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "legged_robot_mpc_controller/mpc/common/model/ModelSettings.h"
#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/model/Types.h"

namespace ocs2::humanoid {

/**
 * Keeps the two contact points' sideways span, in the base's heading frame, within [min, max]: h >= 0 with
 *   h = (w - min, max - w),  w = (p_0 - p_1) . (-sin yaw, cos yaw),
 * p_0 and p_1 the first and second contact frames' positions (left, right). The span ignores the base's roll, so the
 * body may still sway over the tires; it keeps a stepping gait from catching the base with ever wider footholds. Use
 * it with a squared hinge penalty (StateSoftConstraint), in contact and in swing alike.
 */
class StanceWidthConstraint final : public StateConstraintCppAd {
 public:
  StanceWidthConstraint(scalar_t minWidth, scalar_t maxWidth, const PinocchioInterface& pinocchioInterface,
                        const MpcRobotModelBase<ad_scalar_t>& mpcRobotModel, const ModelSettings& modelSettings);
  ~StanceWidthConstraint() override = default;
  StanceWidthConstraint* clone() const override { return new StanceWidthConstraint(*this); }

  size_t getNumConstraints(scalar_t /*time*/) const override { return 2; }
  vector_t getParameters(scalar_t /*time*/, const PreComputation& /*preComputation*/) const override {
    return (vector_t(2) << minWidth_, maxWidth_).finished();
  }
  ad_vector_t constraintFunction(ad_scalar_t time, const ad_vector_t& state,
                                 const ad_vector_t& parameters) const override;

 private:
  StanceWidthConstraint(const StanceWidthConstraint& other);

  scalar_t minWidth_, maxWidth_;
  PinocchioInterfaceCppAd pinocchioInterfaceCppAd_;
  std::unique_ptr<MpcRobotModelBase<ad_scalar_t>> mpcRobotModelPtr_;
  std::vector<std::string> contactNames_;
};

}  // namespace ocs2::humanoid
