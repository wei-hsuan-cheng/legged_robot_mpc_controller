#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ocs2::humanoid {

/** One-shot vertical jump reference, not a periodic swing gait or a feasibility certificate. */
struct JumpReference {
  struct Costs {
    bool activate = false;
    double baseVelocityZ = 50.0;
    std::vector<double> jointPositions;
    double torqueBarrierScale = 20.0;
    double velocityBarrierScale = 3.0;
  };
  struct Settings {
    bool activate = false;
    double apexRise = 0.30;  // Base rise above its starting height, not wheel clearance [m].
    double crouchHeight = 0.25;
    double takeoffHeight = 0.44;
    double tuckHeight = 0.32;
    double crouchDuration = 0.50;
    double thrustDuration = 0.20;
    double landingDuration = 0.30;
    double recoveryDuration = 0.60;
  };
  struct Sample { double height, velocity, acceleration, legHeight; };
  Settings settings;
  double initialHeight, takeoffVelocity, flightDuration;

  JumpReference(Settings config, double height) : settings(config), initialHeight(height) {
    const double rise = height + settings.apexRise - settings.takeoffHeight;
    if (!(rise > 0.0) || !(settings.crouchHeight < settings.takeoffHeight)) {
      throw std::invalid_argument("jump needs apex above takeoff and crouch below takeoff");
    }
    for (double value : {height, settings.apexRise, settings.crouchHeight, settings.takeoffHeight,
                         settings.tuckHeight, settings.crouchDuration, settings.thrustDuration,
                         settings.landingDuration, settings.recoveryDuration}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("jump heights and durations must be finite and positive");
      }
    }
    takeoffVelocity = std::sqrt(2.0 * gravity * rise);
    flightDuration = 2.0 * takeoffVelocity / gravity;
  }
  double takeoffTime() const { return settings.crouchDuration + settings.thrustDuration; }
  double touchdownTime() const { return takeoffTime() + flightDuration; }
  double duration() const { return touchdownTime() + settings.landingDuration + settings.recoveryDuration; }

  // Quintic Hermite segment with consistent position, velocity and acceleration endpoints.
  static Sample segment(double t, double T, double p0, double v0, double a0,
                        double p1, double v1, double a1) {
    const double s = std::clamp(t / T, 0.0, 1.0);
    const double c0 = p0, c1 = T*v0, c2 = 0.5*T*T*a0;
    const double dp = p1-c0-c1-c2, dv = T*v1-c1-2*c2, da = T*T*a1-2*c2;
    const double c3 = 10*dp-4*dv+0.5*da, c4 = -15*dp+7*dv-da, c5 = 6*dp-3*dv+0.5*da;
    const double p = c0+s*(c1+s*(c2+s*(c3+s*(c4+s*c5))));
    const double v = (c1+s*(2*c2+s*(3*c3+s*(4*c4+s*5*c5))))/T;
    const double a = (2*c2+s*(6*c3+s*(12*c4+s*20*c5)))/(T*T);
    return {p, v, a, p};
  }
  Sample sample(double t) const {
    const auto& c = settings;
    if (t <= 0) { return {initialHeight, 0, 0, initialHeight}; }
    if (t < c.crouchDuration) {
      return segment(t, c.crouchDuration, initialHeight, 0, 0, c.crouchHeight, 0, 0);
    }
    if (t < takeoffTime()) {
      return segment(t-c.crouchDuration, c.thrustDuration, c.crouchHeight, 0, 0,
                     c.takeoffHeight, takeoffVelocity, -gravity);
    }
    if (t < touchdownTime()) {
      const double f = t-takeoffTime();
      const double tuck = std::pow(std::sin(3.141592653589793*f/flightDuration), 2);
      return {c.takeoffHeight+takeoffVelocity*f-0.5*gravity*f*f, takeoffVelocity-gravity*f, -gravity,
              c.takeoffHeight+(c.tuckHeight-c.takeoffHeight)*tuck};
    }
    if (t < touchdownTime()+c.landingDuration) {
      return segment(t-touchdownTime(), c.landingDuration, c.takeoffHeight, -takeoffVelocity,
                     -gravity, c.crouchHeight, 0, 0);
    }
    if (t < duration()) {
      return segment(t-touchdownTime()-c.landingDuration, c.recoveryDuration,
                     c.crouchHeight, 0, 0, initialHeight, 0, 0);
    }
    return {initialHeight, 0, 0, initialHeight};
  }
  static constexpr double gravity = 9.81;
};

}  // namespace ocs2::humanoid
