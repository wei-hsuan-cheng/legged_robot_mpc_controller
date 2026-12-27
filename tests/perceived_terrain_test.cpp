#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"

#include <cassert>
#include <cmath>
#include <limits>

using ocs2::humanoid::PerceivedTerrain;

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
}
