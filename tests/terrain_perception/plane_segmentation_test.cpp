// Plane segmentation and map processing on synthetic maps: floors, a raised block, a ramp; holes and shadows.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "legged_robot_mpc_controller/perception/MapProcessing.h"
#include "legged_robot_mpc_controller/perception/PlaneSegmentation.h"

using namespace legged_robot_mpc_controller::perception;

namespace {

constexpr double kRamp = 15.0 * M_PI / 180.0;

//! 4 x 2 m at 2 cm (x 0 ... 4): floor, a 0.30 m block over x [1.0, 1.3], floor, a 15 deg ramp over [2.4, 3.2], a
//! plateau; every cell's center at (k + 0.5) 0.02.
double truth(double x) {
  if (x >= 1.0 && x < 1.3) return 0.30;
  if (x < 2.4) return 0.0;
  if (x < 3.2) return std::tan(kRamp) * (x - 2.4);
  return std::tan(kRamp) * 0.8;
}

grid_map::GridMap terrain(double noise, unsigned seed = 3) {
  grid_map::GridMap map({"elevation"});
  map.setFrameId("world");
  map.setGeometry(grid_map::Length(4.0, 2.0), 0.02, grid_map::Position(2.0, 0.0));
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, noise);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    map.at("elevation", *it) = static_cast<float>(truth(p.x()) + (noise > 0.0 ? n(rng) : 0.0));
  }
  return map;
}

const PlanarRegion* regionAt(const std::vector<PlanarRegion>& regions, const grid_map::GridMap& map, double x,
                             double y) {
  const float label = map.atPosition("segmentation", grid_map::Position(x, y));
  for (const auto& r : regions) {
    if (r.label == static_cast<int>(label)) return &r;
  }
  return nullptr;
}

}  // namespace

TEST(PlaneSegmentation, FloorsBlockAndRampAreSeparatePlanes) {
  for (const double noise : {0.0, 0.003}) {
    grid_map::GridMap map = terrain(noise);
    const std::vector<PlanarRegion> regions = segmentPlanes(map, "elevation");
    const PlanarRegion* floor1 = regionAt(regions, map, 0.5, 0.0);
    const PlanarRegion* block = regionAt(regions, map, 1.15, 0.0);
    const PlanarRegion* floor2 = regionAt(regions, map, 1.9, 0.0);
    const PlanarRegion* ramp = regionAt(regions, map, 2.8, 0.0);
    const PlanarRegion* plateau = regionAt(regions, map, 3.7, 0.0);
    ASSERT_TRUE(floor1 && block && floor2 && ramp && plateau) << "noise " << noise;
    EXPECT_NE(floor1, floor2);  // the block cuts the floor
    EXPECT_NE(ramp, floor2);    // RANSAC splits the kinks a window does not see
    EXPECT_NE(ramp, plateau);
    EXPECT_NEAR(block->heightAt(1.15, 0.0), 0.30, 0.003);
    EXPECT_NEAR(std::acos(ramp->normal.z()), kRamp, 2.0 * M_PI / 180.0);
    EXPECT_NEAR(std::acos(floor1->normal.z()), 0.0, 1.0 * M_PI / 180.0);
    // the block's risers are not planar
    EXPECT_EQ(map.atPosition("plane_classification", grid_map::Position(1.01, 0.0)), 0.0f);
    EXPECT_EQ(map.atPosition("plane_classification", grid_map::Position(1.29, 0.0)), 0.0f);
    // the block top's boundary lies inside the block, within the window's half width of its edges
    double lo = 1e9, hi = -1e9;
    for (const Eigen::Vector3d& p : block->boundary.at(0)) {
      lo = std::min(lo, p.x());
      hi = std::max(hi, p.x());
      EXPECT_NEAR(p.z(), 0.30, 0.005);
    }
    EXPECT_GT(lo, 0.99);
    EXPECT_LT(lo, 1.07);
    EXPECT_GT(hi, 1.23);
    EXPECT_LT(hi, 1.31);
    EXPECT_FALSE(block->insets.empty());
  }
}

TEST(MapProcessing, ShadowsTakeTheirOccludersFloorAndOpenRunsStayUnknown) {
  grid_map::GridMap map = terrain(0.0);
  // a shadow behind the block (x 1.30 - 1.70), an open run at the far end (x 3.80 - 4.00), a small enclosed hole
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    const bool shadow = p.x() > 1.3 && p.x() < 1.7;
    const bool open = p.x() > 3.8;
    const bool hole = std::abs(p.x() - 0.5) < 0.05 && std::abs(p.y() - 0.4) < 0.05;
    if (shadow || open || hole) map.at("elevation", *it) = NAN;
  }
  map.convertToDefaultStartIndex();
  processElevation(map, "elevation", "filtered", "known", {}, 0.715);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(1.5, 0.3)), 0.0, 1e-6);  // the floor before the block
  EXPECT_EQ(map.atPosition("known", grid_map::Position(1.5, 0.3)), 1.0f);
  EXPECT_FALSE(std::isfinite(map.atPosition("filtered", grid_map::Position(3.9, 0.0))));
  EXPECT_EQ(map.atPosition("known", grid_map::Position(3.9, 0.0)), 0.0f);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(0.5, 0.4)), 0.0, 1e-6);
  // the median keeps the block's faces where they are
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(1.01, 0.0)), 0.30, 1e-6);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(0.99, 0.0)), 0.0, 1e-6);
}

TEST(MapProcessing, AShadowSeenFromAfarDoesNotBridgeTwoBlocks) {
  // a shadow from the far side of one block to the face of the next: the far cell is the next block's top, the
  // occluder's floor is not
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(4.0, 0.4), 0.02, grid_map::Position(2.0, 0.0));
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    float z = 0.0f;
    if (p.x() > 1.0 && p.x() < 1.2) z = 0.3f;
    if (p.x() > 2.4 && p.x() < 2.6) z = 0.31f;
    if (p.x() >= 1.2 && p.x() <= 2.4) z = NAN;  // all of the gap unseen
    map.at("elevation", *it) = z;
  }
  map.convertToDefaultStartIndex();
  processElevation(map, "elevation", "filtered", "known", {}, 0.715);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(1.8, 0.0)), 0.0, 1e-6);
}

TEST(MapProcessing, AShadowPastADropIsFilledFurther) {
  // a 1.4 m platform to x 2.0, then the floor from x 3.5: the 1.5 m shadow past its far edge is the floor; a 1.5 m run
  // that does not drop stays unknown
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(5.0, 0.4), 0.02, grid_map::Position(2.5, 0.0));
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    map.at("elevation", *it) = p.x() >= 2.0 && p.x() < 3.5 ? NAN : p.x() < 2.0 ? 1.4f : 0.0f;
  }
  map.convertToDefaultStartIndex();
  grid_map::GridMap level = map;
  processElevation(map, "elevation", "filtered", "known", {}, 2.1);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(2.7, 0.0)), 0.0, 1e-6);
  EXPECT_EQ(map.atPosition("known", grid_map::Position(2.7, 0.0)), 1.0f);
  for (grid_map::GridMapIterator it(level); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    level.getPosition(*it, p);
    if (p.x() >= 3.5) level.at("elevation", *it) = 1.4f;
  }
  processElevation(level, "elevation", "filtered", "known", {}, 2.1);
  EXPECT_EQ(level.atPosition("known", grid_map::Position(2.7, 0.0)), 0.0f);
}

TEST(MapProcessing, AnUnseenRunOnATreadNotBelowTheSensorTakesTheTread) {
  // up a staircase: the floor, a 0.28 m tread from x 1.0 with an unseen run x 1.5 - 1.9 on it; seen from 0.4 m (0.12 m
  // above the tread, grazing) the run is the tread, seen from 1.0 m it is a shadow on the floor before the tread
  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(4.0, 0.4), 0.02, grid_map::Position(2.0, 0.0));
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    map.at("elevation", *it) = p.x() > 1.5 && p.x() < 1.9 ? NAN : p.x() > 1.0 ? 0.28f : 0.0f;
  }
  map.convertToDefaultStartIndex();
  grid_map::GridMap fromBelow = map;
  processElevation(fromBelow, "elevation", "filtered", "known", {}, 0.4);
  EXPECT_NEAR(fromBelow.atPosition("filtered", grid_map::Position(1.7, 0.0)), 0.28, 1e-6);
  processElevation(map, "elevation", "filtered", "known", {}, 1.0);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(1.7, 0.0)), 0.0, 1e-6);
}

TEST(MapProcessing, SparselyMeasuredTreadsKeepTheirHeightsAndStrayPointsDoNot) {
  // the floor, a 0.28 m tread from x 1.0 measured often to x 1.4 and then by few scans with gaps of two cells, the
  // next riser at x 2.0; and a 0.3 m block to x 3.2 with points of few scans to x 3.24 (range noise past its edge),
  // its shadow to x 3.8; seen from 1.0 m
  grid_map::GridMap map({"elevation", "count"});
  map.setGeometry(grid_map::Length(4.0, 0.4), 0.02, grid_map::Position(2.0, 0.0));
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    const int cell = static_cast<int>(std::floor(p.x() / 0.02));
    float z = 0.0f, count = 10.0f;
    if (p.x() > 1.0 && p.x() < 2.0) z = 0.28f;
    if (p.x() > 1.4 && p.x() < 2.0) count = 2.0f;
    if (p.x() > 1.4 && p.x() < 2.0 && cell % 3 != 0) z = NAN;
    if (p.x() >= 2.0 && p.x() < 2.4) z = 0.56f;
    if (p.x() > 3.0 && p.x() < 3.24) z = 0.3f;
    if (p.x() > 3.2 && p.x() < 3.24) count = 1.0f;
    if (p.x() >= 3.24 && p.x() < 3.8) z = NAN;
    map.at("elevation", *it) = z;
    map.at("count", *it) = count;
  }
  map.convertToDefaultStartIndex();
  grid_map::GridMap strict = map;
  processElevation(map, "elevation", "filtered", "known", {}, 1.0);
  for (const double x : {1.5, 1.7, 1.9}) {
    EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(x, 0.0)), 0.28, 1e-6) << x;
  }
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(3.5, 0.0)), 0.0, 1e-6);
  EXPECT_NEAR(map.atPosition("filtered", grid_map::Position(3.23, 0.0)), 0.0, 1e-6);
  ProcessingSettings counts;
  counts.strayBand = 10.0;  // the count alone: the sparse tread is a shadow on the floor before it
  processElevation(strict, "elevation", "filtered", "known", counts, 1.0);
  EXPECT_NEAR(strict.atPosition("filtered", grid_map::Position(1.7, 0.0)), 0.0, 1e-6);
}
