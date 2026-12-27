#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainGaitSupervisor.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainStepPlanner.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

using ocs2::humanoid::PerceivedTerrain;
using ocs2::humanoid::TerrainGaitSettings;
using ocs2::humanoid::TerrainGaitSupervisor;
using ocs2::humanoid::TerrainStepPlanner;
using ocs2::humanoid::TerrainStepSettings;

namespace {

// A 2 x 1 m map at 2 cm, x in [-0.5, 1.5]: height(x) per cell, label(x) per cell (0: in no plane).
std::shared_ptr<PerceivedTerrain> makeMap(double (*height)(double), int (*label)(double), double stamp) {
  auto map = std::make_shared<PerceivedTerrain>();
  map->resolution = 0.02;
  map->stamp = stamp;
  map->origin << 1.49, 0.49;
  map->elevation.resize(100, 50);
  map->known = Eigen::MatrixXf::Ones(100, 50);
  map->labels.resize(100, 50);
  for (int i = 0; i < 100; ++i) {
    const double x = map->origin.x() - i * map->resolution;
    for (int j = 0; j < 50; ++j) {
      map->elevation(i, j) = static_cast<float>(height(x));
      map->labels(i, j) = static_cast<float>(label(x));
    }
  }
  map->fitRegionNormals();
  return map;
}

double step3cm(double x) { return x < 0.4 ? 0.0 : 0.03; }
int twoPlanes(double x) { return x < 0.4 ? 1 : 2; }
double slope12deg(double x) { return 0.2126 * x; }
int onePlane(double) { return 1; }
double drop6cm(double x) { return x < 0.4 ? 0.06 : 0.0; }
int noPlane(double) { return 0; }
double step12cm(double x) { return x < 0.4 ? 0.0 : 0.12; }
double wall40cm(double x) { return x < 0.4 ? 0.0 : 0.4; }
// 20 cm stairs from x = 0.4 m, 0.4 m treads
double stairs20cm(double x) { return x < 0.4 ? 0.0 : 0.2 * std::min(3, 1 + static_cast<int>((x - 0.4) / 0.4)); }
int stairPlanes(double x) { return x < 0.4 ? 1 : 1 + std::min(3, 1 + static_cast<int>((x - 0.4) / 0.4)); }
// 0.25 m tiles from x = 0.4, alternately 3 cm up and down, one plane each
double tiles(double x) { return x < 0.4 ? 0.0 : (static_cast<int>((x - 0.4) / 0.25) % 2 == 0 ? 0.03 : 0.0); }
int tilePlanes(double x) { return x < 0.4 ? 1 : 2 + static_cast<int>((x - 0.4) / 0.25); }

void checkGaitSupervisor() {
  TerrainGaitSettings settings;
  settings.enabled = true;
  settings.edgeBaseline = 0.08;  // as configured for Pineapple
  const Eigen::Vector2d forward(1.0, 0.0);
  // a 3 cm step 0.4 m ahead between two planes: found, starting at the cell a baseline before it
  const auto step = makeMap(step3cm, twoPlanes, 1.0);
  auto edge = TerrainGaitSupervisor::scanTrack(*step, {0.0, 0.0}, forward, -0.1, 0.6, settings);
  assert(std::abs(edge.height - 0.03) < 1e-6 && edge.distance > 0.3 && edge.distance < 0.41 && !edge.unknown);
  assert(TerrainGaitSupervisor::scanTrack(*step, {0.0, 0.0}, forward, -0.1, 0.3, settings).height < 1e-9);
  // a 12 degree slope: no edge on one plane; off any plane its rise over the baseline (1.7 cm) is below 2.5 cm
  const auto slope = makeMap(slope12deg, onePlane, 1.0);
  // (cells, not points: the residual is a cell's rise, 4 mm here)
  assert(TerrainGaitSupervisor::scanTrack(*slope, {0.0, 0.0}, forward, -0.1, 0.6, settings).height < 0.006);
  // a 3 cm step the segmentation merged into one plane is still an edge: the plane's slope explains little of it
  const auto merged = makeMap(step3cm, onePlane, 1.0);
  assert(TerrainGaitSupervisor::scanTrack(*merged, {0.0, 0.0}, forward, -0.1, 0.6, settings).height > 0.025);
  const auto rough = makeMap(slope12deg, noPlane, 1.0);
  edge = TerrainGaitSupervisor::scanTrack(*rough, {0.0, 0.0}, forward, -0.1, 0.6, settings);
  assert(edge.height > 0.015 && edge.height < settings.edgeHeight);
  // an unknown stretch longer than maxGap ahead
  auto hole = makeMap(step3cm, twoPlanes, 1.0);
  for (int i = 0; i < 100; ++i) {
    const double x = hole->origin.x() - i * hole->resolution;
    if (x > 0.2 && x < 0.4) hole->known.row(i).setZero();
  }
  edge = TerrainGaitSupervisor::scanTrack(*hole, {0.0, 0.0}, forward, -0.1, 0.6, settings);
  assert(edge.unknown && edge.unknownDistance > 0.19 && edge.unknownDistance < 0.23);

  // terrain: roll, see the step 0.4 m ahead at 0.25 m/s (window 0.2 + 0.25 s), step, release once past it
  TerrainGaitSupervisor supervisor(settings);
  TerrainGaitSupervisor::Input in;
  in.command << 0.25, 0.0, 0.0;
  in.terrain = step;
  in.time = 1.0;
  in.tires = {Eigen::Vector2d(-0.2, 0.2), Eigen::Vector2d(-0.2, -0.2)};
  auto decision = supervisor.update(in);
  assert(!decision.stepping && decision.mapFresh);
  in.time = 1.1;
  in.tires = {Eigen::Vector2d(0.0, 0.2), Eigen::Vector2d(0.0, -0.2)};
  decision = supervisor.update(in);
  assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Edge);
  // past the step but within the dwell time: still stepping
  in.time = 1.3;
  in.tires = {Eigen::Vector2d(0.7, 0.2), Eigen::Vector2d(0.7, -0.2)};
  decision = supervisor.update(in);
  assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Dwell);
  in.time = 2.2;
  decision = supervisor.update(in);
  assert(!decision.stepping);
  // a stale map: no terrain request
  TerrainGaitSupervisor stale(settings);
  in.time = 5.0;
  in.tires = {Eigen::Vector2d(0.0, 0.2), Eigen::Vector2d(0.0, -0.2)};
  decision = stale.update(in);
  assert(!decision.stepping && !decision.mapFresh);

  // a map dropout while stepping over an edge keeps the steps for mapHoldTime
  TerrainGaitSupervisor dropout(settings);
  in.time = 1.1;
  assert(dropout.update(in).stepping);
  in.time = 1.4;
  assert(dropout.update(in).stepping);
  in.time = 2.2;  // the map (stamp 1.0) is stale, its last fresh verdict 0.8 s old
  decision = dropout.update(in);
  assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Edge && !decision.mapFresh);
  in.time = 2.5;  // the hold is over; the dwell counts from the last (held) request
  decision = dropout.update(in);
  assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Dwell);
  in.time = 3.3;
  assert(!dropout.update(in).stepping);

  // a map off proprioception under the stance tires asks for steps on clear ground, then the dwell holds them
  const auto clear = makeMap(slope12deg, onePlane, 1.0);  // a 12 degree slope on one plane: no edge
  TerrainGaitSupervisor misaligned(settings);
  in.terrain = clear;
  in.time = 1.1;
  in.mapTrusted = false;
  decision = misaligned.update(in);
  assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Misaligned);
  in.mapTrusted = true;
  in.time = 1.5;
  assert(misaligned.update(in).reason == TerrainGaitSupervisor::Reason::Dwell);
  in.time = 2.2;
  assert(!misaligned.update(in).stepping);
  in.terrain = step;

  // tire contact: a 9.25 cm tire centered 3 cm before a 3 cm step rests on its corner, 2.1 cm up
  const auto contactBefore = step->tireContactHeight({0.37, 0.0}, forward, 0.0925);
  assert(contactBefore && *contactBefore > 0.015 && *contactBefore < 0.025);
  assert(std::abs(*step->tireContactHeight({0.2, 0.0}, forward, 0.0925)) < 1e-6);
  assert(std::abs(*step->tireContactHeight({0.6, 0.0}, forward, 0.0925) - 0.03) < 1e-6);
  assert(std::abs(*step->tireContactHeight({0.37, 0.0}, Eigen::Vector2d::Zero(), 0.0925)) < 1e-6);

  // balance: a sideways slide in the rolling gait asks for steps until the low-passed state stays calm
  TerrainGaitSupervisor off(settings);  // off by default
  in.terrain.reset();
  in.lateralVelocity = 0.2;
  in.time = 0.0;
  assert(!off.update(in).stepping);
  settings.balance = true;
  TerrainGaitSupervisor balance(settings);
  double t = 0.0;
  for (in.lateralVelocity = 0.2; t < 1.0; t += 0.01) {
    in.time = t;
    decision = balance.update(in);
    assert(decision.stepping && decision.reason == TerrainGaitSupervisor::Reason::Balance);
  }
  // the filter (0.5 s) reaches 0.17 m/s, decays below 0.08 m/s in about 0.39 s, then 1 s calm
  for (in.lateralVelocity = 0.0; t < 10.0 && balance.update(in).stepping; t += 0.01) in.time = t;
  assert(t > 2.2 && t < 2.6);
  // the first second back on the tires sways: no new balance request yet, then one again
  const double released = t;
  in.lateralVelocity = 0.2;
  in.time = released + 0.5;
  assert(!balance.update(in).stepping);
  in.time = released + 1.1;
  assert(balance.update(in).stepping);
}

void checkStepPlanner() {
  TerrainStepSettings settings;
  settings.enabled = true;
  const Eigen::Vector2d forward(1.0, 0.0);
  const double r = 0.0925;
  // edges: a 3 cm step at x = 0.4 m, within a cell; none on a 12 degree slope, on one plane or in none
  const auto step = makeMap(step3cm, twoPlanes, 0.0);
  auto edges = TerrainStepPlanner::edgesAlong(*step, {0.105, 0.0}, forward, 0.0, 0.8, settings);
  assert(edges.size() == 1 && std::abs(edges[0].distance + 0.105 - 0.4) <= 0.011);
  assert(std::abs(edges[0].rise - 0.03) < 1e-6);
  assert(TerrainStepPlanner::edgesAlong(*makeMap(slope12deg, onePlane, 0.0), {0.0, 0.0}, forward, 0.0, 1.0,
                                        settings).empty());
  assert(TerrainStepPlanner::edgesAlong(*makeMap(slope12deg, noPlane, 0.0), {0.0, 0.0}, forward, 0.0, 1.0,
                                        settings).empty());
  const auto merged = TerrainStepPlanner::edgesAlong(*makeMap(step3cm, onePlane, 0.0), {0.105, 0.0}, forward, 0.0,
                                                     0.8, settings);
  assert(merged.size() == 1 && merged[0].rise > 0.025);
  // a tire's circle meets a 3 cm riser 6.8 cm before it; a drop's corner not at all
  const double reach = TerrainStepPlanner::riserReach(0.03, r);
  assert(std::abs(reach - std::sqrt(r * r - (r - 0.03) * (r - 0.03))) < 1e-12);
  assert(TerrainStepPlanner::riserReach(-0.03, r) == 0.0);

  TerrainStepPlanner planner(settings);
  TerrainStepPlanner::Input in;
  in.time = 0.0;
  in.terrain = step;
  in.tires = {Eigen::Vector2d(0.105, 0.2), Eigen::Vector2d(0.105, -0.2)};
  in.base = Eigen::Vector2d(0.105, 0.0);
  in.direction = forward;
  in.speed = 0.25;
  in.commandSpeed = 0.25;
  in.baseSpeed = 0.25;
  in.radius = r;
  in.height = 0.36;
  // every step: within the swing-time range, landing flat past the edge, its swing clear of the map: lowered by the
  // clearance at its apex (by the apex's share of the height elsewhere), it stays above the ground
  const auto checkStep = [&](const TerrainStepPlanner::Step& s, const PerceivedTerrain& map) {
    const double T = s.touchDown - s.liftOff;
    assert(T >= settings.minSwingTime - 1e-9 && T <= settings.maxSwingTime + 1e-9);
    assert(s.to.x() > s.edgePoint.x() && std::abs(s.to.y() - s.from.y()) < 1e-9);
    const double zm = std::max(s.liftOffHeight, s.landingHeight) + s.apex;
    for (double phase = 0.05; phase <= 0.95; phase += 0.05) {
      const double a = std::clamp((phase - s.xyStart) / (s.xyEnd - s.xyStart), 0.0, 1.0);
      const Eigen::Vector2d p = s.from + a * a * (3.0 - 2.0 * a) * (s.to - s.from);
      const double z = TerrainStepPlanner::swingHeight(phase, s.liftOffHeight, s.landingHeight, zm);
      const double lowered = TerrainStepPlanner::swingHeight(phase, s.liftOffHeight, s.landingHeight,
                                                             zm - settings.clearance);
      const auto ground = map.tireContactHeight(p, forward, r);
      assert(ground && z > *ground && lowered >= *ground - 0.005);
    }
  };
  // both tires reach the 3 cm riser together, a pair: the first lifts off as late as it may while the other stands at
  // its own lift-off point, which lifts a double support after the first's touchdown and lands beside it; the first
  // stands at its landing until the second has landed
  auto plan = planner.plan(in);
  auto& steps = plan.steps;
  assert(!plan.blocked && steps.size() == 2 && steps[0].foot != steps[1].foot);
  const double edgeX = 0.105 + edges[0].distance;
  const double latest =
      (edgeX - TerrainStepPlanner::riserReach(edges[0].rise, r) - settings.liftOffMargin - 0.105) / in.speed;
  assert(std::abs(steps[0].liftOff - latest) < 0.011 / in.speed && !steps[0].late && steps[0].pinsOther);
  // the second lifts a double support after the first's touchdown, or later, once the base's capture point (the base
  // at its speed until that touchdown, then at the command's pace) is captureMargin past the first landing
  const double tau = std::sqrt(0.36 / 9.81);
  const double capture = in.base.x() + in.baseSpeed * (steps[0].touchDown - in.time + tau);
  const double wait = std::max(0.0, steps[0].to.x() + settings.captureMargin - capture) / in.commandSpeed;
  assert(std::abs(steps[1].liftOff - steps[0].touchDown - std::max(settings.doubleSupportTime, wait)) < 1e-9);
  assert(wait > settings.doubleSupportTime && !steps[1].late);
  // the first lands where the base will be at touchdown, here the shortest flat landing past the riser
  assert(steps[0].to.x() <= steps[0].edgePoint.x() + settings.landingMargin + 0.021);
  // once the first has landed (it leaves the schedule), the other tire still steps as the pair's second
  {
    TerrainStepPlanner::Input after = in;
    after.time = steps[0].touchDown + 0.01;
    after.landed[steps[0].foot] = steps[0];
    after.tires[steps[0].foot] = steps[0].to;
    after.tires[steps[1].foot] = steps[1].from;
    after.base = Eigen::Vector2d(steps[0].to.x() - 0.05, 0.0);
    const auto second = planner.plan(after).steps;
    assert(!second.empty() && second[0].foot == steps[1].foot && !second[0].late);
    assert(std::abs(second[0].waitFrom - steps[0].liftOff) < 1e-9);
  }
  // a plan a solve later, the base measured 0.01 m/s faster: fresh, the steps' timing moves; given the last plan, it
  // stays (the mode schedule is not respliced), and with timingTolerance 0 it moves again
  {
    TerrainStepPlanner::Input next = in;
    next.time = in.time + 0.005;
    next.speed = next.baseSpeed = 0.26;
    const auto moved = [&](const std::vector<TerrainStepPlanner::Step>& other) {
      assert(other.size() == steps.size());
      bool any = false;
      for (size_t k = 0; k < other.size(); ++k) {
        assert(other[k].foot == steps[k].foot);
        any = any || std::abs(other[k].liftOff - steps[k].liftOff) > 1e-3 ||
              std::abs(other[k].touchDown - steps[k].touchDown) > 1e-3;
      }
      return any;
    };
    assert(moved(planner.plan(next).steps));
    next.previous = steps;
    const auto kept = planner.plan(next).steps;
    assert(!moved(kept));
    for (size_t k = 0; k < kept.size(); ++k) {
      assert(kept[k].liftOff == steps[k].liftOff && kept[k].touchDown == steps[k].touchDown);
    }
    TerrainStepSettings strict = settings;
    strict.timingTolerance = 0.0;
    assert(moved(TerrainStepPlanner(strict).plan(next).steps));
  }
  assert(std::abs(steps[1].waitFrom - steps[0].liftOff) < 1e-9 && !steps[1].pinsOther);
  assert(std::abs(steps[1].from.x() - steps[0].otherPoint.x()) < 1e-9);
  assert(std::abs(steps[1].from.x() - (edgeX - TerrainStepPlanner::riserReach(edges[0].rise, r) -
                                       settings.liftOffMargin)) < 0.011);
  assert(steps[1].to.x() >= steps[0].to.x() - 0.021);  // under the base, past the first: the tires leapfrog
  assert(std::abs(TerrainStepPlanner::release(steps[0], steps) - steps[1].holdUntil) < 1e-12);
  assert(std::abs(steps[1].holdUntil - steps[1].touchDown - settings.stanceHoldTime) < 1e-12);
  // each tire's treads: up to the stop before the riser until its lift-off, from landingMargin past it after its
  // touchdown; its lift-off point and landing lie inside them. While it stands (from the other tire's pair lift-off,
  // and for liftOffHoldTime before its own), its tread starts standMargin behind where it stands: no rolling back.
  for (const auto& s : steps) {
    const auto& treads = plan.regions[s.foot];
    assert(treads.size() >= 3);
    const double e = s.edgePoint.x();
    const double stop = e - TerrainStepPlanner::riserReach(s.edge.rise, r) - settings.regionMargin;
    const double tire = in.tires[s.foot].x();
    for (size_t k = 0; k < treads.size(); ++k) {
      const auto& tread = treads[k];
      if (tread.end <= s.liftOff + 1e-9) assert(tread.hi <= stop + 1e-9 && s.from.x() <= tread.hi + 1e-9);
      if (tread.start >= s.touchDown - 1e-9) assert(tread.lo >= e + settings.landingMargin - 1e-9);
      if (k > 0 && treads[k - 1].end != s.liftOff) assert(tread.start == treads[k - 1].end);
      if (tread.end == s.liftOff) {  // near its lift-off point (or where it is, if it lags) for liftOffHoldTime
        assert(tread.start <= s.liftOff - settings.liftOffHoldTime + 1e-9);
        assert(tread.lo >= std::min(s.from.x() - in.speed * settings.liftOffHoldTime, tire) - settings.standMargin -
                               1e-9);
      }
    }
    const auto& last = treads.back();
    assert(std::abs(last.lo - (e + settings.landingMargin)) < 1e-9 && last.hi > 100.0 && s.to.x() >= last.lo - 1e-9);
    assert(treads[0].lo < -100.0);
  }
  // the second tire stands where the first left it from the first's lift-off; the first stands while the second
  // swings
  {
    bool standing = false;
    for (const auto& tread : plan.regions[steps[1].foot]) {
      if (tread.start >= steps[0].liftOff - 1e-9 && tread.end <= steps[1].liftOff + 1e-9) {
        standing = true;
        assert(tread.lo >= std::min(steps[0].otherPoint.x(), in.tires[steps[1].foot].x()) - settings.standMargin -
                               1e-9);
      }
    }
    assert(standing);
    standing = false;
    for (const auto& tread : plan.regions[steps[0].foot]) {
      if (tread.start >= steps[1].liftOff - settings.liftOffHoldTime - 1e-9 && tread.end <= steps[1].touchDown + 1e-9) {
        standing = true;
        assert(tread.lo >= steps[0].edgePoint.x() + settings.landingMargin - 1e-9);
        assert(tread.lo >= steps[0].to.x() - settings.standMargin - 1e-9);
        assert(tread.hi <= steps[0].to.x() + settings.standMargin + 1e-9);
      }
    }
    assert(standing);
  }
  for (const auto& s : steps) {
    checkStep(s, *step);
    assert(std::abs(s.landingHeight - 0.03) < 0.005 && std::abs(s.liftOffHeight) < 0.005);
  }
  // the base rises half the step with each tire, by mid-swing
  const double liftDone = std::max(steps[0].liftEnd, steps[1].liftEnd);
  assert(std::abs(TerrainStepPlanner::baseLift(steps, liftDone, 0.0) - 0.03) < 0.003);
  const double liftStart = std::min(steps[0].liftStart, steps[1].liftStart);
  assert(std::abs(TerrainStepPlanner::baseLift(steps, liftStart - 0.01, 0.0)) < 1e-9);
  // a step in the air keeps its lift after a window that ended at mid-swing; a landed one is in its tire's ground
  {
    TerrainStepPlanner::Step early = steps[0];
    early.liftStart = early.liftOff - 0.1;
    early.liftEnd = 0.5 * (early.liftOff + early.touchDown);
    const double rise = early.landingHeight - early.liftOffHeight;
    const double airborne = early.touchDown - 0.01;
    assert(std::abs(TerrainStepPlanner::baseLift({early}, airborne, airborne) - 0.5 * rise) < 1e-9);
    const double landed = early.touchDown + 0.01;
    assert(TerrainStepPlanner::baseLift({early}, landed, landed) == 0.0);
  }
  // the left step latched (in flight): only the right one is planned
  in.latched = {steps[0]};
  in.latched[0].foot = 0;
  auto next = planner.plan(in).steps;
  assert(next.size() == 1 && next[0].foot == 1);
  in.latched.clear();
  // a tire stalled against the riser lifts off as soon as it may (late), the other one standing after it
  in.tires = {Eigen::Vector2d(edgeX - reach, 0.2), Eigen::Vector2d(edgeX - reach, -0.2)};
  in.base = Eigen::Vector2d(edgeX - reach, 0.0);
  steps = planner.plan(in).steps;
  assert(steps.size() == 2 && steps[0].late && !steps[1].late && steps[1].waitFrom == steps[0].liftOff);
  assert(std::abs(steps[0].liftOff - settings.minLeadTime) < 1e-12);
  assert(steps[1].liftOff >= steps[0].touchDown + settings.doubleSupportTime - 1e-12);
  // a higher step takes a higher apex and no shorter a swing: 3 cm against 12 cm (both fit the shortest swing here)
  in.tires = {Eigen::Vector2d(0.105, 0.2), Eigen::Vector2d(0.105, -0.2)};
  in.base = Eigen::Vector2d(0.105, 0.0);
  const auto low = planner.plan(in).steps;
  in.terrain = makeMap(step12cm, twoPlanes, 0.0);
  const auto high = planner.plan(in).steps;
  assert(!low.empty() && high.size() == 2);
  for (const auto& s : high) checkStep(s, *in.terrain);
  assert(high[0].touchDown - high[0].liftOff >= low[0].touchDown - low[0].liftOff - 1e-9 && high[0].apex > low[0].apex);
  assert(std::abs(high[0].landingHeight - 0.12) < 0.005);
  // a 6 cm drop: lift off before tipping over the corner, land where the tire rests flat below
  in.terrain = makeMap(drop6cm, twoPlanes, 0.0);
  in.tires = {Eigen::Vector2d(0.205, 0.2), Eigen::Vector2d(0.205, -0.2)};
  in.base = Eigen::Vector2d(0.205, 0.0);
  steps = planner.plan(in).steps;
  assert(steps.size() == 2 && steps[1].edge.rise < -0.055);
  const double dropX = 0.205 + steps[1].edge.distance;
  assert(std::abs(dropX - 0.4) <= 0.011);
  assert(std::abs(steps[0].liftOff - (dropX - settings.liftOffMargin - 0.205) / in.speed) < 0.011 / in.speed);
  for (const auto& s : steps) {
    checkStep(s, *in.terrain);
    assert(std::abs(s.landingHeight) < 0.005 && s.to.x() >= dropX + TerrainStepPlanner::riserReach(0.06, r));
  }
  // a staircase of 20 cm stairs with 0.4 m treads, a longer horizon: both tires up each stair before the next one
  TerrainStepSettings stairSettings = settings;
  stairSettings.horizon = 5.0;
  TerrainStepPlanner stairPlanner(stairSettings);
  in.terrain = makeMap(stairs20cm, stairPlanes, 0.0);
  in.tires = {Eigen::Vector2d(0.105, 0.2), Eigen::Vector2d(0.105, -0.2)};
  in.base = Eigen::Vector2d(0.105, 0.0);
  const auto stair = stairPlanner.plan(in);
  assert(!stair.blocked && stair.steps.size() >= 4);
  for (size_t k = 0; k < stair.steps.size(); ++k) {
    const auto& s = stair.steps[k];
    checkStep(s, *in.terrain);
    assert(std::abs(s.landingHeight - s.liftOffHeight - 0.2) < 0.01);
    if (k > 0) assert(s.liftOff >= stair.steps[k - 1].touchDown + stairSettings.doubleSupportTime - 1e-9);
    if (k % 2 == 1) assert(s.foot != stair.steps[k - 1].foot && std::abs(s.landingHeight -
                                                                       stair.steps[k - 1].landingHeight) < 0.01);
  }
  // a 20 cm stair's swing is longer: its apex needs it at the tire's top vertical speed, T >= 3 (apex - low) / vmax
  assert(stair.steps[0].touchDown - stair.steps[0].liftOff > low[0].touchDown - low[0].liftOff + 1e-9);
  // a base leaning 4 cm ahead of its tires, with a riser mapped 4 cm early: its lean fades, the staircase still plans
  in.terrain = makeMap([](double x) { return stairs20cm(x + 0.04); }, [](double x) { return stairPlanes(x + 0.04); },
                       0.0);
  in.base = Eigen::Vector2d(0.145, 0.0);
  const auto leaning = stairPlanner.plan(in);
  assert(!leaning.blocked && leaning.steps.size() >= 4);
  in.base = Eigen::Vector2d(0.105, 0.0);
  // a 40 cm wall is out of the legs' reach: blocked, nothing planned past it
  in.terrain = makeMap(wall40cm, twoPlanes, 0.0);
  const auto wall = planner.plan(in);
  assert(wall.blocked && wall.steps.empty() && wall.blockedDistance > 0.0);
  // with minEdgeSpacing: a single step is not crowded, tiles a quarter metre apart are; off by default
  TerrainStepSettings spaced = settings;
  spaced.minEdgeSpacing = 0.5;
  in.terrain = step;
  assert(!TerrainStepPlanner(spaced).crowded(in));
  in.terrain = makeMap(tiles, tilePlanes, 0.0);
  assert(TerrainStepPlanner(spaced).crowded(in) && !planner.crowded(in));
  // too slow, or the edge beyond the horizon: no steps
  in.terrain = makeMap(drop6cm, twoPlanes, 0.0);
  in.speed = 0.04;
  assert(planner.plan(in).steps.empty());
  in.speed = 0.25;
  in.tires = {Eigen::Vector2d(-0.4, 0.2), Eigen::Vector2d(-0.4, -0.2)};
  in.base = Eigen::Vector2d(-0.4, 0.0);
  assert(planner.plan(in).steps.empty());
}

}  // namespace

int main() {
  PerceivedTerrain map;
  map.resolution = 0.02;
  map.stamp = 2.0;
  map.origin << 0.19, 0.19;
  map.elevation.resize(20, 20);
  map.known = Eigen::MatrixXf::Ones(20, 20);
  map.labels = Eigen::MatrixXf::Ones(20, 20);
  for (int i = 0; i < 20; ++i)
    for (int j = 0; j < 20; ++j)
      map.elevation(i,j) = 0.1 * (map.origin.x() - i * map.resolution) + 0.03;
  map.fitRegionNormals();
  const auto surface = map.sample(Eigen::Vector2d(0.025, -0.021));
  assert(surface);
  assert(std::abs(surface->height - 0.0325) < 1e-6);
  assert((surface->normal - Eigen::Vector3d(-0.1, 0.0, 1.0).normalized()).norm() < 1e-6);
  const Eigen::Vector3d point(0.025, -0.021, surface->height);
  const double offset = surface->normal.dot(point);
  assert(std::abs(offset - 0.03 / std::sqrt(1.01)) < 1e-6);
  assert(map.fresh(2.1, 0.5) && !map.fresh(2.6, 0.5) && !map.fresh(1.9, 0.5));
  assert(!map.sample(Eigen::Vector2d(10, 0)));
  assert(!map.sample(Eigen::Vector2d(std::numeric_limits<double>::infinity(), 0)));
  assert(map.maximumAlong(Eigen::Vector2d(-0.1, 0.01), Eigen::Vector2d(0.1, 0.01)));
  map.known(9,9) = 0.0f;
  assert(!map.sample(Eigen::Vector2d(0.01, 0.01)));
  assert(!map.maximumAlong(Eigen::Vector2d(-0.1, 0.01), Eigen::Vector2d(0.1, 0.01)));
  map.resolution = 0.0;
  assert(!map.maximumAlong(Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()));
  checkGaitSupervisor();
  checkStepPlanner();
}
