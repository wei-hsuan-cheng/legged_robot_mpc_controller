#include "legged_robot_mpc_controller/mpc/common/model/JointFriction.h"

#include <stdexcept>

namespace ocs2::humanoid {

namespace {

vector_t toJointVector(const std::vector<scalar_t>& values, size_t jointDim, scalar_t fallback, const std::string& name) {
  if (values.empty()) {
    return vector_t::Constant(static_cast<Eigen::Index>(jointDim), fallback);
  }
  if (values.size() != jointDim) {
    throw std::invalid_argument("[JointFriction] jointFriction." + name + " needs one entry per MPC joint (" +
                                std::to_string(jointDim) + "), got " + std::to_string(values.size()));
  }
  for (const scalar_t value : values) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument("[JointFriction] jointFriction." + name + " entries must be finite and non-negative");
    }
  }
  return Eigen::Map<const vector_t>(values.data(), static_cast<Eigen::Index>(values.size()));
}

}  // namespace

JointFriction JointFriction::create(size_t jointDim, const std::vector<scalar_t>& fc, const std::vector<scalar_t>& fv,
                                    const std::vector<scalar_t>& kc, const std::vector<scalar_t>& as,
                                    const std::vector<scalar_t>& vs, scalar_t coulomb_epsilon) {
  JointFriction friction;
  friction.fc = toJointVector(fc, jointDim, 0.0, "fc");
  friction.fv = toJointVector(fv, jointDim, 0.0, "fv");
  friction.kc = toJointVector(kc, jointDim, 0.0, "kc");
  friction.as = toJointVector(as, jointDim, 0.0, "as");
  friction.vs = toJointVector(vs, jointDim, 0.2, "vs");
  friction.coulomb_epsilon = coulomb_epsilon;
  if ((friction.vs.array() <= 0.0).any()) {
    throw std::invalid_argument("[JointFriction] jointFriction.vs entries must be positive");
  }
  if (!std::isfinite(coulomb_epsilon) || coulomb_epsilon <= 0.0) {
    throw std::invalid_argument("[JointFriction] jointFriction.coulombEpsilon must be positive");
  }
  return friction;
}

bool JointFriction::active() const {
  return (fc.array() > 0.0).any() || (fv.array() > 0.0).any() || (as.array() > 0.0).any() || loadDependent();
}

bool JointFriction::loadDependent() const {
  return (kc.array() > 0.0).any();
}

vector_t JointFriction::getParameters() const {
  vector_t parameters(5 * fc.size() + 1);
  parameters << fc, fv, kc, as, vs, coulomb_epsilon;
  return parameters;
}

}  // namespace ocs2::humanoid
