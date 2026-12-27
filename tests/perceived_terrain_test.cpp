#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainGaitSupervisor.h"

#include <cassert>
#include <cmath>
#include <limits>

using ocs2::humanoid::PerceivedTerrain;
using ocs2::humanoid::TerrainGaitSettings;
using ocs2::humanoid::TerrainGaitSupervisor;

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
int noPlane(double) { return 0; }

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
}
