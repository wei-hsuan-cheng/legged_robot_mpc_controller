#include "legged_robot_mpc_controller/perception/ElevationMapper.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace legged_robot_mpc_controller::perception {

ElevationMapper::ElevationMapper(const MapperSettings& settings, const std::string& frameId)
    : settings_(settings), map_({"elevation", "variance", "count"}) {
  if (!(settings.resolution > 0.0) || !(settings.lengthX > 0.0) || !(settings.lengthY > 0.0) ||
      !(settings.maxVariance > settings.minVariance) || !(settings.minVariance > 0.0)) {
    throw std::invalid_argument("ElevationMapper: resolution, lengths > 0 and 0 < min variance < max variance");
  }
  map_.setFrameId(frameId);
  map_.setBasicLayers({"elevation", "variance"});
}

void ElevationMapper::follow(const Eigen::Vector2d& basePosition, double yaw) {
  const grid_map::Position center =
      basePosition + settings_.centerAhead * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
  if (!placed_) {
    // cell centers at world multiples of the resolution plus half a cell, whatever the start
    const double r = settings_.resolution;
    const grid_map::Position snapped((std::floor(center.x() / r) + 0.5) * r, (std::floor(center.y() / r) + 0.5) * r);
    const int nx = std::max(1, static_cast<int>(std::lround(settings_.lengthX / r)));
    const int ny = std::max(1, static_cast<int>(std::lround(settings_.lengthY / r)));
    const grid_map::Position origin = snapped + 0.5 * r * grid_map::Position(nx % 2 ? 0 : 1, ny % 2 ? 0 : 1);
    map_.setGeometry(grid_map::Length(nx * r, ny * r), r, origin);
    map_.clearAll();
    placed_ = true;
    return;
  }
  map_.move(center);
}

void ElevationMapper::initializePatch(const Eigen::Vector2d& center, const Eigen::Vector2d& halfSize, double height,
                                      double variance) {
  if (!placed_) throw std::logic_error("ElevationMapper: follow() before initializePatch()");
  auto& elevation = map_["elevation"];
  auto& var = map_["variance"];
  auto& count = map_["count"];
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map_.getPosition(*it, p);
    if (std::abs(p.x() - center.x()) <= halfSize.x() && std::abs(p.y() - center.y()) <= halfSize.y()) {
      const grid_map::Index i(*it);
      elevation(i(0), i(1)) = static_cast<float>(height);
      var(i(0), i(1)) = static_cast<float>(std::clamp(variance, settings_.minVariance, settings_.maxVariance));
      count(i(0), i(1)) = kSeedCount;
    }
  }
}

double ElevationMapper::pointVariance(const Eigen::Vector3d& point, const Eigen::Vector3d& origin) const {
  const Eigen::Vector3d ray = point - origin;
  const double range = ray.norm();
  if (!(range > 1e-9)) return settings_.minVariance;
  const double dz = ray.z() / range;
  const double lateral = settings_.beamAngle * range;
  const double v = settings_.rangeNoise * settings_.rangeNoise * dz * dz + lateral * lateral * (1.0 - dz * dz);
  return std::max(v, settings_.minVariance);
}

ElevationMapper::ScanStats ElevationMapper::addScan(const std::vector<Eigen::Vector3d>& points,
                                                    const std::vector<double>& variances, double time,
                                                    const std::vector<Eigen::Vector3d>& origins) {
  if (points.size() != variances.size() || (!origins.empty() && origins.size() != points.size()))
    throw std::invalid_argument("ElevationMapper::addScan: one variance (and one origin, if any) per point");
  if (!placed_) throw std::logic_error("ElevationMapper: follow() before addScan()");
  ScanStats stats;
  auto& elevation = map_["elevation"];
  auto& variance = map_["variance"];
  auto& count = map_["count"];
  // the variance grows with time (pose uncertainty); with the simulator's pose it is 0
  if (settings_.varianceGrowth > 0.0 && std::isfinite(lastTime_) && time > lastTime_) {
    variance.array() += static_cast<float>(settings_.varianceGrowth * (time - lastTime_));
  }
  lastTime_ = time;
  // per cell the top surface of the scan: its highest point, then the inverse-variance mean of the points within the
  // Mahalanobis gate of it. Points on a vertical face below the top are not the ground; the mean, not the highest
  // point, keeps the range noise of near, steep rays from raising the cell (the max of n noisy returns is biased).
  const grid_map::Size size = map_.getSize();
  const int n = size(0) * size(1);
  std::vector<float> best(static_cast<std::size_t>(n), -std::numeric_limits<float>::infinity());
  std::vector<float> bestVariance(static_cast<std::size_t>(n), 0.0f);
  std::vector<int> touched, cellOf(points.size(), -1);
  for (std::size_t k = 0; k < points.size(); ++k) {
    grid_map::Index index;
    // grid_map takes a point on the map's lower edge as inside but returns the index one past the last cell
    if (!map_.getIndex(points[k].head<2>(), index) || !grid_map::checkIfIndexInRange(index, size)) continue;
    ++stats.points;
    const int linear = index(0) + index(1) * size(0);
    cellOf[k] = linear;
    if (best[linear] == -std::numeric_limits<float>::infinity()) touched.push_back(linear);
    if (points[k].z() > best[linear]) {
      best[linear] = static_cast<float>(points[k].z());
      bestVariance[linear] = static_cast<float>(variances[k]);
    }
  }
  std::vector<double> weight(static_cast<std::size_t>(n), 0.0), weighted(static_cast<std::size_t>(n), 0.0);
  for (std::size_t k = 0; k < points.size(); ++k) {
    const int linear = cellOf[k];
    if (linear < 0) continue;
    const double v = std::max(variances[k], settings_.minVariance);
    if (best[linear] - points[k].z() > settings_.mahalanobisThreshold * std::sqrt(v + bestVariance[linear])) continue;
    weight[linear] += 1.0 / v;
    weighted[linear] += points[k].z() / v;
  }
  for (const int linear : touched) {
    best[linear] = static_cast<float>(weighted[linear] / weight[linear]);
    bestVariance[linear] = static_cast<float>(1.0 / weight[linear]);
  }
  stats.cells = static_cast<int>(touched.size());
  if (settings_.driftCompensation) compensateDrift(best, touched, stats);
  const float minVariance = static_cast<float>(settings_.minVariance);
  const float maxVariance = static_cast<float>(settings_.maxVariance);
  for (const int linear : touched) {
    const int i = linear % size(0), j = linear / size(0);
    float& h = elevation(i, j);
    float& v = variance(i, j);
    float& c = count(i, j);
    const float z = best[linear];
    const float vz = std::max(bestVariance[linear], minVariance);
    if (!std::isfinite(h) || !std::isfinite(v) || v > maxVariance) {
      h = z;
      v = vz;
      c = 1.0f;
      ++stats.reset;
      continue;
    }
    const float distance = std::abs(z - h) / std::sqrt(v + vz);
    if (distance > settings_.mahalanobisThreshold) {
      v += static_cast<float>(settings_.multiHeightNoise);  // past max variance, the next measurement replaces it
      ++stats.rejected;
      continue;
    }
    h = (v * z + vz * h) / (v + vz);
    v = std::max(v * vz / (v + vz), minVariance);
    c = std::isfinite(c) ? c + 1.0f : 1.0f;
    ++stats.fused;
  }
  if (!origins.empty() && settings_.visibilityLength > 0.0) visibilityCleanup(points, origins, stats);
  return stats;
}

void ElevationMapper::compensateDrift(const std::vector<float>& best, const std::vector<int>& touched,
                                      ScanStats& stats) {
  auto& elevation = map_["elevation"];
  const auto& variance = map_["variance"];
  const grid_map::Size size = map_.getSize();
  std::vector<float> differences;
  differences.reserve(touched.size());
  for (const int linear : touched) {
    const int i = linear % size(0), j = linear / size(0);
    const float h = elevation(i, j), v = variance(i, j);
    if (!std::isfinite(h) || !std::isfinite(v) || v > settings_.driftMaxVariance) continue;
    const float d = best[linear] - h;
    if (std::abs(d) <= settings_.driftInlier) differences.push_back(d);
  }
  stats.driftCells = static_cast<int>(differences.size());
  if (stats.driftCells < settings_.driftMinCells) return;
  auto middle = differences.begin() + differences.size() / 2;
  std::nth_element(differences.begin(), middle, differences.end());
  stats.drift = std::clamp(static_cast<double>(*middle), -settings_.driftMaxStep, settings_.driftMaxStep);
  elevation.array() += static_cast<float>(stats.drift);  // NaN (unknown) cells stay NaN
}

void ElevationMapper::visibilityCleanup(const std::vector<Eigen::Vector3d>& points,
                                        const std::vector<Eigen::Vector3d>& origins, ScanStats& stats) {
  auto& elevation = map_["elevation"];
  auto& variance = map_["variance"];
  auto& count = map_["count"];
  const grid_map::Size size = map_.getSize();
  const double step = settings_.resolution;
  // the cells within the range noise of a point are its own surface: a ray goes past its true point by the noise
  const double skip = std::max(settings_.visibilitySkip * settings_.rangeNoise, 0.5 * step);
  std::vector<std::uint16_t> rays(static_cast<std::size_t>(size(0) * size(1)), 0);
  std::vector<int> touched;
  for (std::size_t k = 0; k < points.size(); ++k) {
    const Eigen::Vector3d ray = points[k] - origins[k];
    const double range = ray.norm();
    if (!(range > skip)) continue;
    int last = -1;
    for (double s = range - skip; s > std::max(range - settings_.visibilityLength, 0.0); s -= step) {
      const Eigen::Vector3d q = origins[k] + (s / range) * ray;
      grid_map::Index index;
      if (!map_.getIndex(q.head<2>(), index) || !grid_map::checkIfIndexInRange(index, size)) continue;
      const int linear = index(0) + index(1) * size(0);
      if (linear == last) continue;
      last = linear;
      const float h = elevation(index(0), index(1));
      const float v = variance(index(0), index(1));
      if (!std::isfinite(h)) continue;
      const double clearance = std::max(settings_.visibilityClearance, 3.0 * std::sqrt(std::max(v, 0.0f)));
      if (q.z() + clearance < h) {
        if (rays[linear]++ == 0) touched.push_back(linear);
      }
    }
  }
  stats.seenThrough = static_cast<int>(touched.size());
  for (const int linear : touched) {
    const int i = linear % size(0), j = linear / size(0);
    float& v = variance(i, j);
    v += static_cast<float>(settings_.multiHeightNoise * rays[linear]);
    if (v > settings_.maxVariance) {
      elevation(i, j) = std::numeric_limits<float>::quiet_NaN();
      v = std::numeric_limits<float>::quiet_NaN();
      count(i, j) = std::numeric_limits<float>::quiet_NaN();
      ++stats.cleared;
    }
  }
}

}  // namespace legged_robot_mpc_controller::perception
