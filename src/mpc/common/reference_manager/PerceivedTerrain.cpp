#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"

#include <algorithm>
#include <cmath>
#include <Eigen/Eigenvalues>

namespace ocs2::humanoid {

void PerceivedTerrain::fitRegionNormals() {
  struct Moments {
    size_t count{0};
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d squared{Eigen::Matrix3d::Zero()};
  };
  std::unordered_map<int, Moments> moments;
  for (int i = 0; i < elevation.rows(); ++i) {
    for (int j = 0; j < elevation.cols(); ++j) {
      if (!std::isfinite(elevation(i,j)) || !std::isfinite(labels(i,j)) || labels(i,j) < 1 ||
          !std::isfinite(known(i,j)) || known(i,j) < 0.5) continue;
      const Eigen::Vector3d p(origin.x() - i * resolution, origin.y() - j * resolution, elevation(i,j));
      auto& m = moments[static_cast<int>(labels(i,j))];
      ++m.count;
      m.sum += p;
      m.squared.noalias() += p * p.transpose();
    }
  }
  normals.clear();
  for (const auto& [id, m] : moments) {
    if (m.count < 6) continue;
    const Eigen::Vector3d mean = m.sum / m.count;
    const Eigen::Matrix3d covariance = m.squared / m.count - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if (eig.info() != Eigen::Success || eig.eigenvalues()(1) < 1e-7) continue;
    Eigen::Vector3d n = eig.eigenvectors().col(0);
    if (n.z() < 0.0) n = -n;
    if (n.z() > 0.8) normals.emplace(id, n);
  }
}

std::optional<PerceivedTerrain::Surface> PerceivedTerrain::sample(const Eigen::Vector2d& xy) const {
  if (!xy.allFinite() || !(resolution > 0.0)) return std::nullopt;
  const Eigen::Vector2d cell = (origin - xy) / resolution;
  if (!cell.allFinite() || cell.x() < -0.5 || cell.y() < -0.5 ||
      cell.x() >= elevation.rows() - 0.5 || cell.y() >= elevation.cols() - 0.5) return std::nullopt;
  const int i = static_cast<int>(std::floor(cell.x() + 0.5));
  const int j = static_cast<int>(std::floor(cell.y() + 0.5));
  if (i < 0 || j < 0 || i >= elevation.rows() || j >= elevation.cols()) return std::nullopt;
  const double z = elevation(i,j);
  if (!std::isfinite(z) || !std::isfinite(known(i,j)) || known(i,j) < 0.5) return std::nullopt;
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  if (std::isfinite(labels(i,j))) {
    const auto found = normals.find(static_cast<int>(labels(i,j)));
    if (found != normals.end()) normal = found->second;
  }
  const Eigen::Vector2d center = origin - resolution * Eigen::Vector2d(i,j);
  return Surface{z - normal.head<2>().dot(xy - center) / normal.z(), normal};
}

std::optional<PerceivedTerrain::Cell> PerceivedTerrain::cell(const Eigen::Vector2d& xy) const {
  if (!xy.allFinite() || !(resolution > 0.0)) return std::nullopt;
  const Eigen::Vector2d index = (origin - xy) / resolution;
  const int i = static_cast<int>(std::floor(index.x() + 0.5));
  const int j = static_cast<int>(std::floor(index.y() + 0.5));
  if (i < 0 || j < 0 || i >= elevation.rows() || j >= elevation.cols()) return std::nullopt;
  const double z = elevation(i,j);
  if (!std::isfinite(z) || !std::isfinite(known(i,j)) || known(i,j) < 0.5) return std::nullopt;
  const float label = labels.size() == elevation.size() ? labels(i,j) : 0.0f;
  return Cell{z, std::isfinite(label) && label > 0.0f ? static_cast<int>(label) : 0};
}

std::optional<double> PerceivedTerrain::maximumAlong(const Eigen::Vector2d& from, const Eigen::Vector2d& to) const {
  if (!(resolution > 0.0) || !from.allFinite() || !to.allFinite() ||
      (to - from).norm() > resolution * (elevation.rows() + elevation.cols())) return std::nullopt;
  const int count = std::max(1, static_cast<int>(std::ceil((to - from).norm() / resolution)));
  double maximum = -INFINITY;
  for (int i = 0; i <= count; ++i) {
    const auto surface = sample(from + (to - from) * (static_cast<double>(i) / count));
    if (!surface) return std::nullopt;
    maximum = std::max(maximum, surface->height);
  }
  return maximum;
}

std::optional<double> PerceivedTerrain::tireContactHeight(const Eigen::Vector2d& xy, const Eigen::Vector2d& direction,
                                                          double radius) const {
  const auto center = cell(xy);
  if (!center) return std::nullopt;
  if (!(radius > 0.0) || !direction.allFinite() || direction.norm() < 1e-6) return center->height;
  const Eigen::Vector2d along = direction.normalized();
  double contact = center->height;
  for (double s = resolution; s < radius; s += resolution) {
    const double drop = radius - std::sqrt(radius * radius - s * s);
    for (const double side : {-1.0, 1.0}) {
      if (const auto point = cell(xy + side * s * along)) contact = std::max(contact, point->height - drop);
    }
  }
  return contact;
}

}  // namespace ocs2::humanoid
