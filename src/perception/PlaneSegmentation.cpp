#include "legged_robot_mpc_controller/perception/PlaneSegmentation.h"

#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace legged_robot_mpc_controller::perception {
namespace {

constexpr double kDeg = M_PI / 180.0;
constexpr int kUpsampling = 3;  // RSL's contour extraction upsamples the mask so that contours run along cell edges

struct Fit {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  double meanSquaredError = std::numeric_limits<double>::infinity();
  bool valid = false;
};

//! The least-squares plane of points given by their sum and sum of outer products (RSL's
//! normalAndErrorFromCovariance): the normal points up; undefined if the points lie on a line.
Fit fitFromMoments(int n, const Eigen::Vector3d& sum, const Eigen::Matrix3d& sumSquared) {
  Fit f;
  if (n < 3) return f;
  f.mean = sum / n;
  const Eigen::Matrix3d covariance = sumSquared / n - f.mean * f.mean.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
  solver.computeDirect(covariance, Eigen::ComputeEigenvectors);
  if (!(solver.eigenvalues()(1) > 1e-8)) return f;
  f.normal = solver.eigenvectors().col(0);
  if (f.normal.z() < 0.0) f.normal = -f.normal;
  f.meanSquaredError = std::max(solver.eigenvalues()(0), 0.0);
  f.valid = true;
  return f;
}

Fit fitPoints(const std::vector<Eigen::Vector3d>& points, const std::vector<int>& use) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d sumSquared = Eigen::Matrix3d::Zero();
  for (const int k : use) {
    sum += points[k];
    sumSquared.noalias() += points[k] * points[k].transpose();
  }
  return fitFromMoments(static_cast<int>(use.size()), sum, sumSquared);
}

}  // namespace

double PlanarRegion::heightAt(double x, double y) const {
  return support.z() - (normal.x() * (x - support.x()) + normal.y() * (y - support.y())) / normal.z();
}

std::vector<PlanarRegion> segmentPlanes(grid_map::GridMap& map, const std::string& layer,
                                        const SegmentationSettings& s) {
  if (!map.isDefaultStartIndex()) throw std::invalid_argument("segmentPlanes: the map at its default start index");
  if (s.kernelSize < 3 || s.kernelSize % 2 == 0) throw std::invalid_argument("segmentPlanes: an odd kernel >= 3");
  const grid_map::Matrix& h = map.get(layer);
  const int rows = static_cast<int>(h.rows()), cols = static_cast<int>(h.cols());
  const double res = map.getResolution();
  grid_map::Position origin;  // the center of cell (0, 0); index (i, j) lies at origin - res (i, j)
  map.getPosition(grid_map::Index(0, 0), origin);
  auto world = [&](double i, double j, double z) {
    return Eigen::Vector3d(origin.x() - i * res, origin.y() - j * res, z);
  };

  // 1. the sliding window: local normals and planarity
  const int half = s.kernelSize / 2;
  const double errorSquared = s.planePatchErrorThreshold * s.planePatchErrorThreshold;
  const double localCos = std::cos(s.localPlaneInclinationThreshold * kDeg);
  std::vector<Eigen::Vector3d> normals(static_cast<std::size_t>(rows * cols), Eigen::Vector3d::UnitZ());
  cv::Mat planar(rows, cols, CV_8U, cv::Scalar(0));
  for (int j = 0; j < cols; ++j) {
    for (int i = 0; i < rows; ++i) {
      if (!std::isfinite(h(i, j))) continue;
      int n = 0;
      Eigen::Vector3d sum = Eigen::Vector3d::Zero();
      Eigen::Matrix3d sumSquared = Eigen::Matrix3d::Zero();
      for (int dj = -half; dj <= half; ++dj) {
        for (int di = -half; di <= half; ++di) {
          const int a = i + di, b = j + dj;
          if (a < 0 || b < 0 || a >= rows || b >= cols || !std::isfinite(h(a, b))) continue;
          const Eigen::Vector3d p(-di * res, -dj * res, h(a, b));
          ++n;
          sum += p;
          sumSquared.noalias() += p * p.transpose();
        }
      }
      const Fit f = fitFromMoments(n, sum, sumSquared);
      if (!f.valid) continue;
      normals[i + j * rows] = f.normal;
      planar.at<uchar>(i, j) = (f.meanSquaredError < errorSquared && f.normal.z() > localCos) ? 1 : 0;
    }
  }
  if (s.planarityOpeningFilter > 0) {
    const int size = 2 * s.planarityOpeningFilter + 1;
    cv::morphologyEx(planar, planar, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_CROSS, cv::Size(size, size)),
                     cv::Point(-1, -1), 1, cv::BORDER_REPLICATE);
  }

  // 2. connected planar components
  cv::Mat components;
  const int numComponents = cv::connectedComponents(planar, components, s.connectivity, CV_32S);
  std::vector<std::vector<int>> members(static_cast<std::size_t>(numComponents));
  for (int j = 0; j < cols; ++j) {
    for (int i = 0; i < rows; ++i) {
      const int c = components.at<int>(i, j);
      if (c > 0) members[c].push_back(i + j * rows);
    }
  }

  // 3. a plane per component, or RANSAC planes split into connected pieces
  const double inclinationCos = std::cos(s.planeInclinationThreshold * kDeg);
  const double angleCos = std::cos(s.globalPlaneFitAngleError * kDeg);
  const double ransacCos = std::cos(s.ransacNormalThreshold * kDeg);
  cv::Mat labels(rows, cols, CV_32S, cv::Scalar(0));
  std::vector<PlanarRegion> regions;
  std::mt19937 rng(0);  // deterministic, as RSL seeds CGAL's RANSAC
  auto addRegion = [&](const std::vector<int>& cells, const std::vector<Eigen::Vector3d>& points) {
    std::vector<int> all(cells.size());
    for (std::size_t k = 0; k < cells.size(); ++k) all[k] = static_cast<int>(k);
    const Fit f = fitPoints(points, all);
    if (!f.valid || f.normal.z() <= inclinationCos) return;
    PlanarRegion region;
    region.label = static_cast<int>(regions.size()) + 1;
    region.normal = f.normal;
    region.support = f.mean;
    region.cells = static_cast<int>(cells.size());
    for (const int c : cells) labels.at<int>(c % rows, c / rows) = region.label;
    regions.push_back(region);
  };
  for (int c = 1; c < numComponents; ++c) {
    const std::vector<int>& cells = members[c];
    if (static_cast<int>(cells.size()) < std::max(3, s.minNumberPointsPerLabel)) continue;
    std::vector<Eigen::Vector3d> points;
    points.reserve(cells.size());
    for (const int k : cells) points.push_back(world(k % rows, k / rows, h(k % rows, k / rows)));
    std::vector<int> all(cells.size());
    for (std::size_t k = 0; k < cells.size(); ++k) all[k] = static_cast<int>(k);
    const Fit f = fitPoints(points, all);
    if (!f.valid) continue;
    bool global = true;
    for (std::size_t k = 0; k < cells.size() && global; ++k) {
      global = std::abs(f.normal.dot(points[k] - f.mean)) < s.globalPlaneFitDistanceError &&
               normals[cells[k]].dot(f.normal) > angleCos;
    }
    if (global || !s.includeRansacRefinement) {
      if (global) addRegion(cells, points);
      continue;
    }
    // RANSAC: the plane with the most inliers (distance and normal) among the remaining cells, refit, split into
    // connected pieces, removed; again until too few cells remain
    std::vector<int> remaining = all;
    for (int plane = 0; plane < s.ransacMaxPlanes && static_cast<int>(remaining.size()) >= s.minNumberPointsPerLabel;
         ++plane) {
      std::uniform_int_distribution<std::size_t> pick(0, remaining.size() - 1);
      auto inliersOf = [&](const Eigen::Vector3d& n, const Eigen::Vector3d& p0) {
        std::vector<int> in;
        for (const int k : remaining) {
          if (std::abs(n.dot(points[k] - p0)) < s.ransacEpsilon && normals[cells[k]].dot(n) > ransacCos)
            in.push_back(k);
        }
        return in;
      };
      std::vector<int> best;
      for (int it = 0; it < s.ransacIterations; ++it) {
        const int a = remaining[pick(rng)], b = remaining[pick(rng)], d = remaining[pick(rng)];
        Eigen::Vector3d n = (points[b] - points[a]).cross(points[d] - points[a]);
        if (n.norm() < 1e-9) continue;
        n.normalize();
        if (n.z() < 0.0) n = -n;
        std::vector<int> in = inliersOf(n, points[a]);
        if (in.size() > best.size()) best = std::move(in);
      }
      if (static_cast<int>(best.size()) < s.minNumberPointsPerLabel) break;
      const Fit refit = fitPoints(points, best);
      if (refit.valid) {
        std::vector<int> in = inliersOf(refit.normal, refit.mean);
        if (in.size() >= best.size()) best = std::move(in);
      }
      cv::Mat mask(rows, cols, CV_8U, cv::Scalar(0));
      for (const int k : best) mask.at<uchar>(cells[k] % rows, cells[k] / rows) = 1;
      cv::Mat pieces;
      const int numPieces = cv::connectedComponents(mask, pieces, s.connectivity, CV_32S);
      std::vector<std::vector<int>> pieceCells(static_cast<std::size_t>(numPieces));
      std::vector<std::vector<Eigen::Vector3d>> piecePoints(static_cast<std::size_t>(numPieces));
      for (const int k : best) {
        const int piece = pieces.at<int>(cells[k] % rows, cells[k] / rows);
        pieceCells[piece].push_back(cells[k]);
        piecePoints[piece].push_back(points[k]);
      }
      for (int piece = 1; piece < numPieces; ++piece) {
        if (static_cast<int>(pieceCells[piece].size()) >= s.minNumberPointsPerLabel) {
          addRegion(pieceCells[piece], piecePoints[piece]);
        }
      }
      std::vector<char> used(cells.size(), 0);
      for (const int k : best) used[k] = 1;
      std::vector<int> rest;
      for (const int k : remaining) {
        if (!used[k]) rest.push_back(k);
      }
      remaining.swap(rest);
    }
  }

  // the layers
  grid_map::Matrix classification(rows, cols), segmentation(rows, cols);
  for (int j = 0; j < cols; ++j) {
    for (int i = 0; i < rows; ++i) {
      const bool known = std::isfinite(h(i, j));
      const int label = labels.at<int>(i, j);
      classification(i, j) = known ? (label > 0 ? 1.0f : 0.0f) : NAN;
      segmentation(i, j) = known ? static_cast<float>(label) : NAN;
    }
  }
  map.add("plane_classification", classification);
  map.add("segmentation", segmentation);

  // 4. contours on the 3x upsampled mask, simplified, on the region's plane
  auto toPolygon = [&](const std::vector<cv::Point>& contour, const PlanarRegion& region) {
    std::vector<cv::Point> simplified;
    cv::approxPolyDP(contour, simplified, s.contourTolerance * kUpsampling, true);
    std::vector<Eigen::Vector3d> polygon;
    for (const cv::Point& p : simplified) {
      const double i = (p.y + 0.5) / kUpsampling - 0.5, j = (p.x + 0.5) / kUpsampling - 0.5;
      Eigen::Vector3d w = world(i, j, 0.0);
      w.z() = region.heightAt(w.x(), w.y());
      polygon.push_back(w);
    }
    return polygon;
  };
  for (PlanarRegion& region : regions) {
    cv::Mat mask = labels == region.label;  // 255 inside
    cv::Mat large;
    cv::resize(mask, large, cv::Size(), kUpsampling, kUpsampling, cv::INTER_NEAREST);
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(large, contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);
    int outer = -1;
    for (int k = 0; k < static_cast<int>(contours.size()); ++k) {
      if (hierarchy[k][3] < 0 && (outer < 0 || cv::contourArea(contours[k]) > cv::contourArea(contours[outer])))
        outer = k;
    }
    if (outer < 0) continue;
    region.boundary.push_back(toPolygon(contours[outer], region));
    for (int k = 0; k < static_cast<int>(contours.size()); ++k) {
      if (hierarchy[k][3] == outer) region.boundary.push_back(toPolygon(contours[k], region));
    }
    if (s.contourMargin > 0) {
      cv::Mat eroded;
      const int size = 2 * s.contourMargin * kUpsampling + 1;
      cv::erode(large, eroded, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size)), cv::Point(-1, -1), 1,
                cv::BORDER_CONSTANT, cv::Scalar(0));
      std::vector<std::vector<cv::Point>> insets;
      cv::findContours(eroded, insets, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto& inset : insets) region.insets.push_back(toPolygon(inset, region));
    }
  }
  return regions;
}

}  // namespace legged_robot_mpc_controller::perception
