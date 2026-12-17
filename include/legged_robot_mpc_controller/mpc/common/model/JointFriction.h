#pragma once

#include <cmath>
#include <string>
#include <vector>

#include <cppad/cg.hpp>

#include <ocs2_core/Types.h>
#include <ocs2_core/automatic_differentiation/Types.h>

namespace ocs2::humanoid {

/**
 * Friction of the MPC joints, a sliding law (Coulomb, load-dependent, viscous, Stribeck):
 *
 *   tau_f = (fc + kc * |tau_load|) * tanh(v / coulomb_epsilon) + fv * v
 *         + as * exp(-(v / vs)^2) * tanh(v / coulomb_epsilon)
 *
 * tau_f is the extra motor torque that overcomes the friction. tau_load is the gravity torque g(q).
 * One entry per MPC joint, in MPC joint order. All zero = no friction.
 */
struct JointFriction {
  vector_t fc;                     // Coulomb friction [Nm]
  vector_t fv;                     // viscous friction [Nm/(rad/s)]
  vector_t kc;                     // load-dependent Coulomb coefficient [-]
  vector_t as;                     // Stribeck amplitude [Nm]
  vector_t vs;                     // Stribeck velocity [rad/s], > 0
  scalar_t coulomb_epsilon = 0.01;  // Coulomb transition width [rad/s], > 0

  /** An empty array means zero for every joint (vs: 0.2). Throws std::invalid_argument on a wrong size or value. */
  static JointFriction create(size_t jointDim, const std::vector<scalar_t>& fc, const std::vector<scalar_t>& fv,
                              const std::vector<scalar_t>& kc, const std::vector<scalar_t>& as, const std::vector<scalar_t>& vs,
                              scalar_t coulomb_epsilon);

  /** True if any joint has friction. */
  bool active() const;
  /** True if any joint has kc > 0, i.e. the law needs tau_load. */
  bool loadDependent() const;
  /** [fc; fv; kc; as; vs; coulomb_epsilon], the parameter vector of the generated libraries. */
  vector_t getParameters() const;
};

template <typename SCALAR_T>
SCALAR_T smoothSign(const SCALAR_T& velocity, const SCALAR_T& coulomb_epsilon) {
  using std::tanh;  // CppAD's overload is found by argument-dependent lookup
  return tanh(velocity / coulomb_epsilon);
}

/** The friction law above, for scalar_t and ad_scalar_t. parameters: JointFriction::getParameters(). */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> computeFrictionCompensation(const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& v,
                                                                       const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& tau_load,
                                                                       const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& parameters) {
  using std::abs;
  using std::exp;
  const Eigen::Index nv = v.size();
  const auto fc = parameters.segment(0, nv);
  const auto fv = parameters.segment(nv, nv);
  const auto kc = parameters.segment(2 * nv, nv);
  const auto as = parameters.segment(3 * nv, nv);
  const auto vs = parameters.segment(4 * nv, nv);
  const SCALAR_T coulomb_epsilon = parameters(5 * nv);

  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> tau_friction(nv);
  for (Eigen::Index i = 0; i < nv; ++i) {
    const SCALAR_T r = v(i) / vs(i);
    const SCALAR_T stribeck = as(i) * exp(-r * r) * smoothSign<SCALAR_T>(v(i), coulomb_epsilon);
    // An empty tau_load leaves the load-dependent part out (no joint uses it).
    const SCALAR_T coulomb = tau_load.size() == nv ? SCALAR_T(fc(i) + kc(i) * abs(tau_load(i))) : SCALAR_T(fc(i));
    tau_friction(i) = coulomb * smoothSign<SCALAR_T>(v(i), coulomb_epsilon) + fv(i) * v(i) + stribeck;
  }
  return tau_friction;
}

}  // namespace ocs2::humanoid
