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
    // Foot-clearance mode (footClearance > 0): the tires follow their own clearance profile in flight, peaking at
    // footPeakPhase of the flight (after the base apex when above takeoffVelocity / (g flightDuration): 0.5 if
    // touchdownHeight = takeoffHeight), and the legs retract by it: leg height = base height - clearance.
    // tuckHeight is then unused. 0 keeps the tuck toward tuckHeight.
    double footClearance = 0.0;
    double footPeakPhase = 0.6;
    double landingHeight = 0.0;  // Landing compression height [m]; 0: crouchHeight.
    // Foot-clearance mode: base height when the tires meet the ground [m] (the legs reach down first); 0: takeoffHeight.
    // Above takeoffHeight the flight ends earlier and slower, leaving the landing more travel to brake.
    double touchdownHeight = 0.0;
    // Largest difference between the two tires' ground heights a jump starts from [m]. Each leg then takes the
    // posture-table row of its own length, the base height above its tire's ground, so both tires leave and meet
    // their own ground together (ProceduralMpcMotionManager).
    double maxGroundHeightDifference = 0.01;
    // Start limits. The jump carries the commanded forward speed and yaw rate (bounded by these; in flight the
    // values at takeoff) and starts from the current height, recovering to the commanded one; the flight itself is
    // the same at any start, which only needs every leg posture of the jump inside the posture table. A request
    // waits (the reference held within these limits, without sideways speed) until the robot is within them, or
    // rejects after the wait.
    double maxStartSpeed = 0.15;    // forward base speed [m/s]
    double maxStartYawRate = 0.20;  // [rad/s]
  };
  struct Sample { double height, velocity, acceleration, legHeight, clearance = 0.0; };
  Settings settings;
  // initialHeight: the nominal standing height the flight is designed from (apex = initialHeight + apexRise).
  // startHeight/startVelocity: where the crouch starts (the base 0.1 s after the request); endHeight: where the
  // recovery ends. All three default to initialHeight at rest.
  double initialHeight, takeoffVelocity, flightDuration, touchdownVelocity;
  double startHeight, startVelocity, endHeight;

  JumpReference(Settings config, double height) : JumpReference(config, height, height, 0.0, height) {}
  JumpReference(Settings config, double height, double start, double startSpeed, double end)
      : settings(config), initialHeight(height), startHeight(start), startVelocity(startSpeed), endHeight(end) {
    const double rise = height + settings.apexRise - settings.takeoffHeight;
    if (!(rise > 0.0) || !(settings.crouchHeight < settings.takeoffHeight)) {
      throw std::invalid_argument("jump needs apex above takeoff and crouch below takeoff");
    }
    if (!std::isfinite(start) || start <= 0.0 || !std::isfinite(end) || end <= 0.0 || !std::isfinite(startSpeed)) {
      throw std::invalid_argument("jump start and end heights must be finite and positive");
    }
    if (settings.footClearance < 0.0 || !(settings.footPeakPhase > 0.0 && settings.footPeakPhase < 1.0) ||
        settings.landingHeight < 0.0) {
      throw std::invalid_argument("jump footClearance and landingHeight must be >= 0, footPeakPhase in (0, 1)");
    }
    for (double value : {height, settings.apexRise, settings.crouchHeight, settings.takeoffHeight,
                         settings.tuckHeight, settings.crouchDuration, settings.thrustDuration,
                         settings.landingDuration, settings.recoveryDuration}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("jump heights and durations must be finite and positive");
      }
    }
    takeoffVelocity = std::sqrt(2.0 * gravity * rise);
    const double drop = touchdownHeight() - settings.takeoffHeight;  // touchdown above takeoff: a shorter flight
    if (!(takeoffVelocity * takeoffVelocity > 2.0 * gravity * drop)) {
      throw std::invalid_argument("jump touchdownHeight must lie below the flight apex");
    }
    flightDuration = (takeoffVelocity + std::sqrt(takeoffVelocity * takeoffVelocity - 2.0 * gravity * drop)) / gravity;
    touchdownVelocity = takeoffVelocity - gravity * flightDuration;  // negative: falling
  }
  double touchdownHeight() const {
    return settings.footClearance > 0.0 && settings.touchdownHeight > 0.0 ? settings.touchdownHeight : settings.takeoffHeight;
  }
  double landingHeight() const { return settings.landingHeight > 0.0 ? settings.landingHeight : settings.crouchHeight; }
  // Normalized tire-clearance profile over the flight, u in [0, 1]: 0 at takeoff and touchdown with zero velocity and
  // acceleration (the tires leave and meet the ground at rest), 1 at u = footPeakPhase.
  double footProfile(double u) const {
    const double phi = settings.footPeakPhase;
    if (u <= 0.0 || u >= 1.0) { return 0.0; }
    return u < phi ? segment(u, phi, 0, 0, 0, 1, 0, 0).height : segment(u - phi, 1.0 - phi, 1, 0, 0, 0, 0, 0).height;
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
    if (t <= 0) {  // before the crouch: the start motion, extrapolated
      const double h = startHeight + startVelocity * t;
      return {h, startVelocity, 0, h};
    }
    if (t < c.crouchDuration) {
      return segment(t, c.crouchDuration, startHeight, startVelocity, 0, c.crouchHeight, 0, 0);
    }
    if (t < takeoffTime()) {
      return segment(t-c.crouchDuration, c.thrustDuration, c.crouchHeight, 0, 0,
                     c.takeoffHeight, takeoffVelocity, -gravity);
    }
    if (t < touchdownTime()) {
      const double f = t-takeoffTime();
      const double height = c.takeoffHeight+takeoffVelocity*f-0.5*gravity*f*f;
      if (c.footClearance > 0.0) {
        const double clearance = c.footClearance * footProfile(f / flightDuration);
        return {height, takeoffVelocity-gravity*f, -gravity, height - clearance, clearance};
      }
      const double tuck = std::pow(std::sin(3.141592653589793*f/flightDuration), 2);
      return {height, takeoffVelocity-gravity*f, -gravity,
              c.takeoffHeight+(c.tuckHeight-c.takeoffHeight)*tuck};
    }
    if (t < touchdownTime()+c.landingDuration) {
      return segment(t-touchdownTime(), c.landingDuration, touchdownHeight(), touchdownVelocity,
                     -gravity, landingHeight(), 0, 0);
    }
    if (t < duration()) {
      return segment(t-touchdownTime()-c.landingDuration, c.recoveryDuration,
                     landingHeight(), 0, 0, endHeight, 0, 0);
    }
    return {endHeight, 0, 0, endHeight};
  }
  static constexpr double gravity = 9.81;
};

}  // namespace ocs2::humanoid
