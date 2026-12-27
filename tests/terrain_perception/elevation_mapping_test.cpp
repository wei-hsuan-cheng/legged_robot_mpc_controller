#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "legged_robot_mpc_controller/perception/ElevationMapper.h"
#include "legged_robot_mpc_controller/perception/ros_conversions.hpp"

using namespace legged_robot_mpc_controller::perception;

TEST(ElevationMapping, TopSurfaceMeanThenKalmanFusion) {
  MapperSettings settings;
  settings.centerAhead = 0.0;
  ElevationMapper mapper(settings, "odom");
  mapper.follow(Eigen::Vector2d::Zero(), 0.0);
  // two noisy returns of one surface: their mean, not the higher one; a return far below (a riser) is not the top
  const auto first = mapper.addScan({{0.01, 0.01, 0.10}, {0.01, 0.01, 0.11}, {0.01, 0.01, -0.2}}, {1e-4, 1e-4, 1e-4},
                                    1.0);
  EXPECT_EQ(first.cells, 1);
  EXPECT_EQ(first.reset, 1);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.105, 1e-6);
  EXPECT_NEAR(mapper.map().atPosition("variance", {0.01, 0.01}), 5e-5, 1e-8);
  const auto second = mapper.addScan({{0.01, 0.01, 0.115}}, {5e-5}, 1.1);
  EXPECT_EQ(second.fused, 1);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.11, 1e-6);
  EXPECT_NEAR(mapper.map().atPosition("variance", {0.01, 0.01}), 2.5e-5, 1e-8);
  EXPECT_EQ(mapper.map().getFrameId(), "odom");
}

TEST(ElevationMapping, DriftCompensationMovesTheWholeMap) {
  MapperSettings settings;
  settings.centerAhead = 0.0;
  settings.driftCompensation = true;
  settings.driftMinCells = 3;
  ElevationMapper mapper(settings);
  mapper.follow(Eigen::Vector2d::Zero(), 0.0);
  std::vector<Eigen::Vector3d> ground;
  for (int i = 0; i < 5; ++i) ground.emplace_back(0.01 + 0.02 * i, 0.01, 0.0);
  ground.emplace_back(-0.31, 0.01, 0.0);  // a cell the next scan does not see
  mapper.addScan(ground, std::vector<double>(ground.size(), 1e-4), 1.0);
  // the odometry frame sank 1 cm: the same ground measures 1 cm higher
  std::vector<Eigen::Vector3d> raised(ground.begin(), ground.begin() + 5);
  for (auto& p : raised) p.z() += 0.01;
  const auto stats = mapper.addScan(raised, std::vector<double>(raised.size(), 1e-4), 1.1);
  EXPECT_EQ(stats.driftCells, 5);
  EXPECT_NEAR(stats.drift, 0.01, 1e-6);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.01, 1e-6);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {-0.31, 0.01}), 0.01, 1e-6);  // unseen, moved with the map
}

TEST(ElevationMapping, ContradictionsEventuallyReplaceOldSurface) {
  MapperSettings settings;
  settings.centerAhead = 0.0;
  ElevationMapper mapper(settings);
  mapper.follow(Eigen::Vector2d::Zero(), 0.0);
  mapper.addScan({{0.01, 0.01, 0.0}}, {1e-4}, 1.0);
  EXPECT_EQ(mapper.addScan({{0.01, 0.01, 0.5}}, {1e-4}, 1.1).rejected, 1);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.0, 1e-6);
  for (int k = 0; k < 10; ++k) mapper.addScan({{0.01, 0.01, 0.5}}, {1e-4}, 1.2 + k * 0.1);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.5, 1e-6);
}

TEST(ElevationMapping, SeedPatchDoesNotFillUnknownMap) {
  MapperSettings settings;
  settings.centerAhead = 0.0;
  ElevationMapper mapper(settings);
  mapper.follow(Eigen::Vector2d::Zero(), 0.0);
  mapper.initializePatch({0, 0}, {0.2, 0.2}, 0.0, 1e-4);
  EXPECT_NEAR(mapper.map().atPosition("elevation", {0.01, 0.01}), 0.0, 1e-6);
  EXPECT_FALSE(std::isfinite(mapper.map().atPosition("elevation", {1.0, 0.0})));
  EXPECT_THROW(mapper.addScan({{0, 0, 0}}, {}, 1.0), std::invalid_argument);
}

TEST(ElevationMapping, RangeVarianceProjectsOntoHeight) {
  MapperSettings settings;
  settings.rangeNoise = 0.02;
  ElevationMapper mapper(settings);
  EXPECT_NEAR(mapper.pointVariance({0, 0, 0}, {0, 0, 1}), 0.0004, 1e-12);
  EXPECT_NEAR(mapper.pointVariance({1, 0, 1}, {0, 0, 1}), settings.minVariance, 1e-12);
}

TEST(CloudConversion, PreservesLivoxAbsoluteTimestampsAndSkipsInvalidReturns) {
  std_msgs::msg::Header header;
  header.frame_id = "mid360_link";
  header.stamp.sec = 5;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto message = toLivoxCloud({{1, 2, 3}, {nan, 0, 0}, {4, 5, 6}},
                              {5.01e9, 5.02e9, 5.03e9}, header);
  const auto cloud = readCloud(message);
  ASSERT_EQ(cloud.xyz.size(), 2u);
  ASSERT_EQ(cloud.time.size(), 2u);
  EXPECT_TRUE(cloud.perPointTime);
  EXPECT_NEAR(cloud.time.front(), 5.01, 1e-9);
  EXPECT_NEAR(cloud.time.back(), 5.03, 1e-9);
  EXPECT_FLOAT_EQ(cloud.xyz.back().x(), 4.0f);
}
