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

  // Foot-clearance mode: the tires follow their own profile, peaking after the base apex, and the legs retract to
  // (base height - clearance); the landing compresses to landingHeight.
  JumpReference::Settings feet;
  feet.apexRise = 0.10; feet.crouchHeight = 0.20; feet.takeoffHeight = 0.30; feet.thrustDuration = 0.12;
  feet.footClearance = 0.30; feet.footPeakPhase = 0.6; feet.landingHeight = 0.26;
  JumpReference f(feet, 0.36);
  const double to = f.takeoffTime(), td = f.touchdownTime(), Tf = f.flightDuration;
  assert(std::abs(f.sample(to + 1e-9).clearance) < 1e-6 && std::abs(f.sample(td - 1e-9).clearance) < 1e-6);
  const auto peak = f.sample(to + 0.6 * Tf);
  assert(std::abs(peak.clearance - 0.30) < 1e-9);
  assert(std::abs(peak.legHeight - (peak.height - 0.30)) < 1e-12);
  assert(f.sample(to + 0.5 * Tf).clearance < 0.30);                       // base apex first, tires later
  double highest = 0.0, when = 0.0;
  for (double s = 0.0; s <= Tf; s += 1e-4) {
    const double c = f.sample(to + s).clearance;
    if (c > highest) { highest = c; when = s; }
  }
  assert(std::abs(when - 0.6 * Tf) < 2e-3 && highest <= 0.30 + 1e-9);
  for (double t : {to, to + 0.6 * Tf, td}) {                              // leg height is C1 through the phase joints
    const auto a = f.sample(t - 1e-6), b = f.sample(t + 1e-6), c = f.sample(t - 3e-6), d = f.sample(t + 3e-6);
    assert(std::abs(a.legHeight - b.legHeight) < 1e-5);
    assert(std::abs((a.legHeight - c.legHeight) - (d.legHeight - b.legHeight)) < 1e-6);
  }
  assert(std::abs(f.sample(td + feet.landingDuration).height - 0.26) < 1e-9);
  assert(std::abs(f.sample(f.duration() - 1e-9).height - 0.36) < 1e-6);
  // The legs reach down: touchdown at 0.38 m ends the flight earlier, slower, and the landing starts there.
  feet.touchdownHeight = 0.38;
  JumpReference g(feet, 0.36);
  assert(g.flightDuration < Tf && g.touchdownVelocity < 0.0 && g.touchdownVelocity > -g.takeoffVelocity);
  const auto down = g.sample(g.touchdownTime() - 1e-9);
  assert(std::abs(down.height - 0.38) < 1e-6 && std::abs(down.legHeight - 0.38) < 1e-6 && std::abs(down.clearance) < 1e-6);
  const auto a = g.sample(g.touchdownTime() - 1e-7), b = g.sample(g.touchdownTime() + 1e-7);
  assert(std::abs(a.height - b.height) < 1e-6 && std::abs(a.velocity - b.velocity) < 1e-4);
  assert(std::abs(g.sample(g.touchdownTime() + feet.landingDuration).height - 0.26) < 1e-9);
  // Another start (height and vertical speed) and end: the same flight, the crouch from the start motion (C1 there,
  // extrapolated before it), the recovery to the end height.
  JumpReference m(feet, 0.36, 0.30, 0.2, 0.42);
  assert(m.takeoffVelocity == g.takeoffVelocity && m.flightDuration == g.flightDuration && m.duration() == g.duration());
  for (double f : {0.0, 0.1, 0.25}) {
    const auto mf = m.sample(m.takeoffTime() + f), gf = g.sample(g.takeoffTime() + f);
    assert(mf.height == gf.height && mf.legHeight == gf.legHeight);
  }
  assert(std::abs(m.sample(-0.1).height - 0.28) < 1e-12 && m.sample(-0.1).velocity == 0.2);
  const auto m0 = m.sample(-1e-7), m1 = m.sample(1e-7);
  assert(std::abs(m0.height - m1.height) < 1e-7 && std::abs(m0.velocity - m1.velocity) < 1e-5);
  assert(std::abs(m.sample(m.settings.crouchDuration - 1e-9).height - feet.crouchHeight) < 1e-6);
  assert(std::abs(m.sample(m.duration() - 1e-9).height - 0.42) < 1e-6 && m.sample(m.duration() + 1).height == 0.42);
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
