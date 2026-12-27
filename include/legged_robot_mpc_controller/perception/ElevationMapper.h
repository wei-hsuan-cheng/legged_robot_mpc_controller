#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <grid_map_core/grid_map_core.hpp>

namespace legged_robot_mpc_controller::perception {

/// A robot-centric 2.5D elevation map fused on the CPU from range points, after Fankhauser et al., RA-L 2018
/// and elevation_mapping: each point's height variance from the
/// sensor's noise model, per cell the highest point of a scan, a 1D Kalman update of the cell gated by the
/// Mahalanobis distance, and "multi-height noise" added to a cell that a scan contradicts, so that a cell that
/// changed (an edge first seen at a grazing angle, a moved object) is measured anew after a few scans. A ray that
/// passes below a cell's height on its way to its point contradicts the cell too (the visibility cleanup of
/// elevation_mapping and elevation_mapping_cupy): a cell that many rays see through, such as one set by a point on a
/// riser that the range noise moved toward the sensor, is cleared at once. The layer "count" holds the scans that
/// measured each cell since it was last set: the map's processing takes a cell that few scans saw (a point the noise
/// moved into a shadow, where nothing contradicts it) as unknown.
/// Drift compensation (elevation_mapping_cupy's, Miki et al. 2022): the map frame's height drifts against the ground
/// when it comes from odometry (a wheel KF does not observe its height on a ramp). Each scan's median height
/// difference to the map's confident cells moves the whole map, so the cells the sensor no longer sees (under and
/// behind the robot) stay consistent with the ones it measures now.
struct MapperSettings {
  double lengthX = 5.6;               // map size along the world x ... [m]
  double lengthY = 2.4;               // ... and y [m]
  double resolution = 0.02;           // [m]
  double centerAhead = 1.0;           // the map's center ahead of the base along its heading [m]
  double rangeNoise = 0.02;           // the sensor's range noise, std [m]
  double beamAngle = 0.0;             // its lateral noise, std per meter of range [rad]
  double minVariance = 1e-5;          // a cell's height variance stays in [min, max] [m^2]; ...
  double maxVariance = 0.0025;        // ... above max its next measurement replaces it
  double mahalanobisThreshold = 2.5;  // a point more than this many std (cell and point) off contradicts the cell
  double multiHeightNoise = 5e-4;     // added to a contradicted cell's variance, once per scan [m^2]
  double varianceGrowth = 0.0;        // every cell's variance grows this much per second (pose drift) [m^2/s]
  double visibilityLength = 0.3;      // the visibility cleanup checks the cells this far before a point (0: off) ...
  double visibilitySkip = 2.5;        // ... but not those within this many range-noise std of it [m, std]
  double visibilityClearance = 0.02;  // a ray this far below a cell's height (or 3 std, if more) sees through it [m]
  bool driftCompensation = false;     // move the map by each scan's median height difference ...
  int driftMinCells = 100;            // ... measured on at least this many cells ...
  double driftMaxVariance = 4e-4;     // ... whose variance is at most this [m^2] ...
  double driftInlier = 0.05;          // ... and whose difference is within this (edges and new objects excluded) [m]
  double driftMaxStep = 0.03;         // the most the map moves per scan [m]
};

class ElevationMapper {
 public:
  struct ScanStats {
    int points = 0;       // inside the map
    int cells = 0;        // cells measured
    int fused = 0;        // Kalman updates
    int rejected = 0;     // contradicted cells (multi-height noise)
    int reset = 0;        // cells set from scratch (unknown, or past the max variance)
    int seenThrough = 0;  // cells that rays passed below (multi-height noise per ray)
    int cleared = 0;      // of those, cells past the max variance: unknown again
    int driftCells = 0;   // cells that measured the drift
    double drift = 0.0;   // the map's height shift by drift compensation [m]
  };

  static constexpr float kSeedCount = 100.0f;  // the count of the start-up patch's cells: trusted

  explicit ElevationMapper(const MapperSettings& settings, const std::string& frameId = "world");

  /// Keeps the map centered `centerAhead` in front of the base (world axes: the map does not turn); cells that
  /// leave are dropped and new ones are unknown.
  void follow(const Eigen::Vector2d& basePosition, double yaw);
  /// A level patch at `height` over center +- halfSize (world axes): the ground under the robot at start-up, which a
  /// sensor that looks ahead does not see (elevation_mapping's initialization of a submap at the footprint).
  void initializePatch(const Eigen::Vector2d& center, const Eigen::Vector2d& halfSize, double height, double variance);
  /// The height variance of a point measured from `origin` by the sensor model: range noise along the ray, lateral
  /// noise across it, projected on z.
  double pointVariance(const Eigen::Vector3d& point, const Eigen::Vector3d& origin) const;
  /// Fuses one scan: points in the map frame, with their height variances, measured at `time` [s], from the sensor
  /// at `origins` (one per point, for the visibility cleanup; empty: no cleanup).
  ScanStats addScan(const std::vector<Eigen::Vector3d>& points, const std::vector<double>& variances, double time,
                    const std::vector<Eigen::Vector3d>& origins = {});

  const grid_map::GridMap& map() const { return map_; }
  grid_map::GridMap& map() { return map_; }
  const MapperSettings& settings() const { return settings_; }
  bool initialized() const { return placed_; }

 private:
  void visibilityCleanup(const std::vector<Eigen::Vector3d>& points, const std::vector<Eigen::Vector3d>& origins,
                         ScanStats& stats);
  void compensateDrift(const std::vector<float>& best, const std::vector<int>& touched, ScanStats& stats);

  MapperSettings settings_;
  grid_map::GridMap map_;
  bool placed_ = false;
  double lastTime_ = std::numeric_limits<double>::quiet_NaN();
};

}  // namespace legged_robot_mpc_controller::perception
