#pragma once

#include <optional>
#include <cmath>
#include <unordered_map>
#include <Eigen/Core>

namespace ocs2::humanoid {

// Immutable, odometry-frame height map. Constructed off the solver thread.
struct PerceivedTerrain {
  struct Surface {
    double height;
    Eigen::Vector3d normal;
  };
  double stamp{0.0}, resolution{0.02};
  Eigen::Vector2d origin{Eigen::Vector2d::Zero()};  // center of cell (0,0); indices run toward -x/-y
  Eigen::MatrixXf elevation, known, labels;
  std::unordered_map<int, Eigen::Vector3d> normals;

  void fitRegionNormals();
  std::optional<Surface> sample(const Eigen::Vector2d& xy) const;
  std::optional<double> maximumAlong(const Eigen::Vector2d& from, const Eigen::Vector2d& to) const;
  bool fresh(double time, double timeout) const {
    return std::isfinite(stamp) && time >= stamp - 0.02 && time - stamp <= timeout;
  }
};

struct TerrainPerceptionSettings {
  bool enabled{false};
  double timeout{0.5};
  double maxStepHeight{0.12};
  double clearance{0.025};
  double maxNormalTilt{0.35};
  double previewTime{0.5};
};

}  // namespace ocs2::humanoid
