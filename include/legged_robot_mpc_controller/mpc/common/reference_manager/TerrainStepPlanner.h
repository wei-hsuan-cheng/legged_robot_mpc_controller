#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"

namespace ocs2::humanoid {

/**
 * Terrain-timed steps for a wheel-legged robot that rolls in its stance (Pineapple): no gait template. Each tire rolls
 * until an edge of the sensed terrain is in its way and steps over it once; when it steps, how long the swing lasts,
 * how high it lifts and where it lands all come from the map and the robot's state.
 *
 * Along each tire's track the map is searched for edges (risers): a height jump of edgeHeight between cells a baseline
 * apart, on one fitted plane only the part its slope does not explain. The track's profile gives, every centimetre,
 * the height a tire's contact point must keep to clear the map under its circle and whether a tire rests flat there.
 * A tire rolling at the base's pace lifts off before its circle meets a riser (sqrt(r^2 - (r - h)^2) before a step
 * up) or tips over a drop's corner, by liftOffMargin, as late as that allows.
 *
 * Each step is then optimized over its swing time, landing point, apex and the swing phases in which the tire moves
 * along the track (up first, or forward first), subject to
 *   - the landing resting flat on the map (no corner under the circle), past the edge, short of the next lift-off;
 *   - the swing clearing the profile by clearance: the apex is the lowest that keeps the swing spline the MPC tracks
 *     (SplineCpg: cubics to and from the mid-swing apex) above it;
 *   - both legs' reach (hip pitch joint to tire centre within [minLegLength, maxLegLength]) along the swing and the
 *     base's move, with the base at baseLift()'s planned height;
 *   - the tire's peak speed, vertical and along the track, within maxFootSpeed;
 * at least cost swingTimeCost * T + apexCost * apex + landingCost * (landing - hip)^2 + liftSpeedCost * vb^2, vb the
 * base's peak vertical speed.
 *
 * On one tire the base is an inverted pendulum (time constant tau = sqrt(nominalHeight / g)). When the other tire would
 * reach its own edge before it could step after this one, the two step as a pair: the other tire stands where it is (or
 * at its own lift-off point) from this step's lift-off, the base vaults over it, and this step lands near where the
 * base will be at touchdown (the shortest step, so the tire left below stands no farther behind the base than that).
 * The landed tire then stands while the base is caught over it, and the other tire lifts at least doubleSupportTime
 * after the touchdown and lands under the base again, past the first (the tires leapfrog). It lifts only once the
 * base's capture point x + v tau is captureMargin past the first landing (measured once that has landed; the base
 * moving at its speed until the touchdown, then at the command's pace): on the first tire alone, a base short of that
 * stalls over it and falls back, as step timing follows the divergent component of motion in Khadiv et al. (T-RO 2020).
 * Each landed tire stands at its landing until the pair's second touchdown, plus stanceHoldTime, then rolls again. A
 * step whose lift-off is within latchTime is final; the caller keeps latched steps in the mode schedule and passes them
 * back. A later step at the same edge as the last plan's keeps that plan's lift-off and swing time while they are
 * feasible and within timingTolerance of the fresh choice, so the mode schedule does not move at every plan.
 *
 * Each tire also gets its tread over time, as Grandia et al. (T-RO 2023, Sec. IV-F) keep a stance foot on its segmented
 * terrain region: from landingMargin past the edge it last stepped over to regionMargin before the point where its
 * circle meets the next riser (or the next drop's edge). While the other tire is about to step or in the air, a tire's
 * tread is standMargin to either side of where it stood then: it stands still (on one tire, rolling it turns the base).
 * For liftOffHoldTime before its own lift-off it may roll on to its lift-off point, not back. The MPC keeps a stance
 * tire there with a soft constraint (FootholdRegionConstraint) and only tracks the planned landing inside it, so it can
 * still move a landing or roll a standing tire for balance.
 *
 * The base follows the steps: each step moves the base height reference by half its rise (baseLift()) in a window
 * the optimization picks along with the rest: from preLiftTime before the lift-off to mid-swing (the base up before
 * the tire swings onto a high step, so the swing leg keeps its length), over the swing, or from mid-swing to a
 * double support after the touchdown (the base still low while the tire left below lifts off).
 */
struct TerrainStepSettings {
  bool enabled{false};
  double minSwingTime{0.25};      // [s]
  double maxSwingTime{0.6};       // [s]
  double doubleSupportTime{0.1};  // between one tire's touchdown and the other's lift-off [s]
  double minStanceTime{0.15};     // a tire rolls at least this long between its own steps [s]
  double liftOffMargin{0.03};     // [m]
  double landingMargin{0.03};     // the landing rests flat this far to either side [m]
  double minLeadTime{0.1};        // [s]
  double latchTime{0.15};         // [s]
  double timingTolerance{0.1};    // a step keeps its lift-off and swing time while this close to a fresh plan's [s]
  double horizon{1.0};            // steps are planned for lift-offs up to this far ahead [s]
  double minSpeed{0.05};          // slower commands plan no steps [m/s]
  double edgeHeight{0.025};       // [m]
  double edgeBaseline{0.08};      // [m]
  double trackHalfWidth{0.03};    // each track is the highest of its center line and this far to either side [m]
  double maxGap{0.12};            // unknown stretches up to this are bridged [m]
  double minEdgeSpacing{0.0};     // closer edges on a track within the horizon: crowded() [m]; 0: never
  double weight{300.0};           // xy weight of a planned swing's foot reference (ocs2.costs.taskSpaceFootCost)
  double clearance{0.03};         // the swing's contact point over the map [m]
  double cornerTolerance{0.01};   // a tire rests flat where its circle meets the map at most this above its cell [m]
  double maxFootSpeed{2.0};       // peak tire speed, vertical and along the track [m/s]
  double nominalHeight{0.36};     // base above the ground under the tires, before baseLift() [m]
  double hipHeight{0.043};        // hip pitch joint above the base origin [m]
  double hipForward{-0.01};       // hip pitch joint ahead of the base origin [m]
  double minLegLength{0.15};      // hip pitch joint to tire centre [m]
  double maxLegLength{0.43};      // [m]
  double preLiftTime{0.2};        // the earliest base move starts this long before a step's lift-off [s]
  double leanTime{0.3};           // the base's lean ahead of the tires' midpoint now fades with this time constant [s]
  double regionMargin{0.01};      // a stance tire's region ends this far before the point its circle meets a riser [m]
  double captureMargin{0.03};     // a pair's second tire lifts once the capture point is this far past the first [m]
  double standMargin{0.02};       // a standing tire's tread: this far to either side of where it stands [m]
  double liftOffHoldTime{0.15};   // a tire stands near its lift-off point (tread) for this long before it lifts [s]
  double swingTimeCost{1.0};      // per second
  double apexCost{4.0};           // per metre of apex over the higher end
  double landingCost{20.0};       // per square metre of landing off the hip
  double liftSpeedCost{1.0};      // per (m/s)^2 of the base's peak vertical speed
  double stanceHoldTime{0.2};     // a landed tire stands this long after the pair's last touchdown [s]
  double stanceHoldWeight{3000.0};  // xy weight of a standing tire (ocs2.costs.taskSpaceFootCost)
  int maxSteps{6};
};

class TerrainStepPlanner {
 public:
  //! A riser on a track: its distance along the track and the signed height change across it.
  struct Edge {
    double distance{0.0};
    double rise{0.0};
  };
  //! A tire's step: times, contact points (xy, odometry frame) and the swing's shape. Heights are the map's.
  struct Step {
    int foot{0};
    double liftOff{0.0}, touchDown{0.0};
    Eigen::Vector2d from{Eigen::Vector2d::Zero()}, to{Eigen::Vector2d::Zero()};
    Edge edge;
    Eigen::Vector2d edgePoint{Eigen::Vector2d::Zero()};  // the riser on the track (xy, odometry frame)
    bool late{false};                                    // the latest lift-off had already passed
    double liftOffHeight{0.0}, landingHeight{0.0};       // contact-point heights at lift-off and touchdown
    double apex{0.0};                                    // the swing's mid-point over the higher end [m]
    double xyStart{0.1}, xyEnd{0.75};                    // swing phases in which the tire moves along the track
    double liftStart{0.0}, liftEnd{0.0};                 // the base moves by half the rise in this window [s]
    double waitFrom{1e30};  // the tire stands at `from` from this time until its lift-off (the pair's second step) [s]
    double holdUntil{0.0};  // the landed tire stands at `to` until this time, then rolls [s]
    bool pinsOther{false};  // the first step of a pair: the other tire stands at otherPoint from this lift-off
    Eigen::Vector2d otherPoint{Eigen::Vector2d::Zero()};
  };
  struct Input {
    double time{0.0};
    std::shared_ptr<const PerceivedTerrain> terrain;
    std::array<Eigen::Vector2d, 2> tires{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};  // contact points now
    Eigen::Vector2d base{Eigen::Vector2d::Zero()};  // base origin now (xy)
    Eigen::Vector2d direction{1.0, 0.0};            // unit, the direction of travel
    double speed{0.0};                              // along direction [m/s]
    double commandSpeed{0.0};                       // the command's, along direction [m/s]
    double baseSpeed{0.0};                          // the base's (measured), along direction [m/s]
    double radius{0.0};                             // tire radius [m]
    double height{0.0};                             // commanded base height over the ground [m]; 0: nominal
    std::vector<Step> latched;   // steps kept in the schedule (lift-off within latchTime, or in flight)
    std::vector<Step> previous;  // the last plan's steps after the latched ones (their timing: timingTolerance)
    std::array<std::optional<Step>, 2> landed;  // each tire's last landed planned step (`to`: where it landed)
    // the tires' contact points over the last seconds, time ascending: where a standing tire was when it began to stand
    std::vector<std::pair<double, std::array<Eigen::Vector2d, 2>>> history;
  };
  //! A stance tire's tread over [start, end]: lo <= direction . p <= hi for its contact point p (odometry frame).
  struct Region {
    double start{0.0}, end{0.0};
    double lo{-1e3}, hi{1e3};
  };
  struct Plan {
    std::vector<Step> steps;      // after the latched ones, by lift-off
    std::array<std::vector<Region>, 2> regions;  // each tire's treads over time, from the latched and planned steps
    bool blocked{false};          // an edge ahead has no feasible step
    bool relaxed{false};          // a pair's second step is out of the legs' reach (kept: its tire cannot stay)
    double blockedDistance{0.0};  // along the track, from the tire, to that step's latest lift-off [m]
    std::string reason;
  };

  explicit TerrainStepPlanner(TerrainStepSettings settings) : settings_(std::move(settings)) {}

  /** New steps after the latched ones within the horizon. */
  Plan plan(const Input& input) const;

  /** Whether a track has two edges closer than minEdgeSpacing, the first within the horizon. */
  bool crowded(const Input& input) const;

  const TerrainStepSettings& settings() const { return settings_; }

  /** Edges along from + s * direction, s in [start, end], sorted by distance. */
  static std::vector<Edge> edgesAlong(const PerceivedTerrain& terrain, const Eigen::Vector2d& from,
                                      const Eigen::Vector2d& direction, double start, double end,
                                      const TerrainStepSettings& settings);

  /** How far before a riser of this rise a tire's circle meets the corner (0 for a drop). */
  static double riserReach(double rise, double radius);

  /** The base height change at time t that the steps ask for: half of each step's rise over its lift window
   * (smoothstep). Steps that landed by `since` are left out: their rise is in their tire's ground. */
  static double baseLift(const std::vector<Step>& steps, double t, double since);

  /** When a landed tire starts rolling again: at the pair's second touchdown (a step of the other tire that waited
   * from this one's lift-off) or at its own holdUntil, whichever is later. */
  static double release(const Step& step, const std::vector<Step>& steps);

  /** The swing spline's contact-point height at phase in [0, 1] (SplineCpg without end velocities). */
  static double swingHeight(double phase, double liftOffHeight, double landingHeight, double apexHeight);

 private:
  TerrainStepSettings settings_;
};

}  // namespace ocs2::humanoid
