#include <cassert>
#include <cmath>
#include "legged_robot_mpc_controller/mpc/common/reference_manager/JumpReference.h"
#include "legged_robot_mpc_controller/mpc/common/cost/TimeScaledPenalty.h"
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>

using ocs2::humanoid::JumpReference;

int main() {
  JumpReference p({}, 0.36);
  const auto apex = p.sample(p.takeoffTime() + 0.5*p.flightDuration);
  assert(std::abs(apex.height - 0.66) < 1e-12);
  assert(std::abs(apex.velocity) < 1e-12);
  assert(std::abs(apex.acceleration + 9.81) < 1e-12);
  assert(std::abs(apex.legHeight - p.settings.tuckHeight) < 1e-12);
  for (double t : {0.0, p.settings.crouchDuration, p.takeoffTime(), p.touchdownTime(),
                   p.touchdownTime()+p.settings.landingDuration, p.duration()}) {
    const auto a = p.sample(t-1e-8), b = p.sample(t+1e-8);
    assert(std::abs(a.height-b.height) < 1e-6);
    assert(std::abs(a.velocity-b.velocity) < 1e-5);
    assert(std::abs(a.acceleration-b.acceleration) < 1e-3);
  }
  for (double t = 0.001; t < p.duration(); t += 0.001) {
    const auto a = p.sample(t-1e-6), b = p.sample(t+1e-6), c = p.sample(t);
    assert(std::abs((b.height-a.height)/2e-6 - c.velocity) < 1e-4);
    assert(std::isfinite(c.height) && c.height > 0.15);
  }
  assert(p.sample(-1).height == 0.36 && p.sample(100).height == 0.36);
  bool rejected = false;
  try {
    auto s = p.settings;
    s.thrustDuration = 0;
    JumpReference invalid(s, 0.36);
  } catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  ocs2::RelaxedBarrierPenalty base({0.05, 0.2});
  ocs2::humanoid::TimeScaledPenalty penalty(std::unique_ptr<ocs2::PenaltyBase>(base.clone()),
                                            [](double t) { return t >= 1 && t < 2 ? 20.0 : 1.0; });
  std::unique_ptr<ocs2::PenaltyBase> clone(penalty.clone());
  for (double t : {0.0, 1.5, 3.0}) {
    const double scale = t == 1.5 ? 20 : 1;
    for (double h : {-1.0, 0.0, 0.1, 0.3, 2.0}) {
      assert(std::abs(penalty.getValue(t, h) - scale*base.getValue(t, h)) < 1e-12);
      assert(std::abs(clone->getDerivative(t, h) - scale*base.getDerivative(t, h)) < 1e-12);
      const double eps = 1e-5;
      assert(std::abs((penalty.getValue(t, h+eps)-penalty.getValue(t, h-eps))/(2*eps)
                      - penalty.getDerivative(t, h)) < 1e-6);
      assert(std::abs((penalty.getDerivative(t, h+eps)-penalty.getDerivative(t, h-eps))/(2*eps)
                      - penalty.getSecondDerivative(t, h)) < 1e-5);
    }
  }
}
