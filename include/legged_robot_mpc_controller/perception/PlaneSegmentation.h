#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <grid_map_core/grid_map_core.hpp>

namespace legged_robot_mpc_controller::perception {

/// Planar regions of an elevation map, after RSL's convex_plane_decomposition (Grandia et al., T-RO 2023;
/// sliding_window_plane_extractor and contour extraction), on the CPU
/// without CGAL:
///   1. a plane fit in a k x k window around every cell: its normal and RMS error; a cell is locally planar if the
///      error is below planePatchErrorThreshold and the normal within localPlaneInclinationThreshold of vertical;
///   2. the planar cells' connected components (cv::connectedComponents);
///   3. per component, a plane fit to its cells: kept if every cell is within globalPlaneFitDistanceError of it and
///      its local normal within globalPlaneFitAngleError, and the plane within planeInclinationThreshold; otherwise
///      split by RANSAC (in place of CGAL's shape detection), each plane's inliers into connected pieces;
///   4. each region's boundary (outer contour and holes, on a 3x upsampled mask as RSL's) and its inset by
///      contourMargin cells, on the region's plane.
/// Steep faces (risers, block sides) are not classified as steppable support regions.
struct SegmentationSettings {
  int kernelSize = 5;                            // sliding window [cells], odd >= 3
  double localPlaneInclinationThreshold = 35.0;  // [deg]
  double planeInclinationThreshold = 30.0;       // [deg]
  double planePatchErrorThreshold = 0.02;        // RMS distance to the window's plane [m]
  int minNumberPointsPerLabel = 20;              // smaller regions are dropped [cells]
  int connectivity = 4;                          // 4 or 8
  int planarityOpeningFilter = 0;                // opening of the planar mask [cells]
  bool includeRansacRefinement = true;
  double globalPlaneFitDistanceError = 0.025;  // [m]
  double globalPlaneFitAngleError = 25.0;      // [deg]
  double ransacEpsilon = 0.025;                // RANSAC inlier distance [m]
  double ransacNormalThreshold = 25.0;         // RANSAC inlier normal deviation [deg]
  int ransacIterations = 200;
  int ransacMaxPlanes = 8;        // per component
  int contourMargin = 1;          // the inset [cells]
  double contourTolerance = 0.5;  // polygon simplification [cells]
};

struct PlanarRegion {
  int label = 0;  // in the map's segmentation layer
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d support = Eigen::Vector3d::Zero();  // a point on the plane (the cells' mean)
  int cells = 0;
  std::vector<std::vector<Eigen::Vector3d>> boundary;  // [0] the outer contour, then the holes (world, on the plane)
  std::vector<std::vector<Eigen::Vector3d>> insets;    // the boundary moved inward by contourMargin

  /// The plane's height at (x, y).
  double heightAt(double x, double y) const;
};

/// Segments `layer` of a map at its default start index; adds `plane_classification` (1 planar, 0 not, NaN unknown)
/// and `segmentation` (the region's label, 0 none, NaN unknown) to the map.
std::vector<PlanarRegion> segmentPlanes(grid_map::GridMap& map, const std::string& layer,
                                        const SegmentationSettings& settings = {});

}  // namespace legged_robot_mpc_controller::perception
