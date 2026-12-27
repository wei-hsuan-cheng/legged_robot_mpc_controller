#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "legged_robot_mpc_controller/perception/PlaneSegmentation.h"

namespace legged_robot_mpc_controller::perception {

/// A cloud in livox_ros_driver2's PointCloud2 layout, as mujoco_ros2_control's Mid-360 model publishes it: x, y, z,
/// intensity (float32), tag, line (uint8), timestamp (float64, absolute [ns]); 26 bytes a point.
sensor_msgs::msg::PointCloud2 toLivoxCloud(const std::vector<Eigen::Vector3f>& points,
                                           const std::vector<double>& timestampsNs, const std_msgs::msg::Header& header,
                                           float intensity = 100.0f);

/// A cloud's points and their times [s]: from `timestamp` (float64 absolute ns, Livox), `time` (float32 s after the
/// stamp, Velodyne/Hesai) or `t` (uint32 ns after the stamp, Ouster); every point at the stamp without one.
struct CloudPoints {
  std::vector<Eigen::Vector3f> xyz;
  std::vector<double> time;
  bool perPointTime = false;
};
CloudPoints readCloud(const sensor_msgs::msg::PointCloud2& cloud);

/// RSL's region colors (convex_plane_decomposition_ros RosVisualizations: MATLAB's default order).
std_msgs::msg::ColorRGBA rslColor(int id, float alpha = 1.0f);

/// The regions' boundaries (or insets) as closed LINE_STRIPs, one color per region (colors[k] for regions[k]), after
/// a DELETEALL: RSL's convertBoundariesToRosMarkers / convertInsetsToRosMarkers. `lift` raises them above the map.
visualization_msgs::msg::MarkerArray regionMarkers(const std::vector<PlanarRegion>& regions,
                                                   const std::vector<int>& colors, const std_msgs::msg::Header& header,
                                                   double lineWidth, bool insets, double lift = 0.005);

}  // namespace legged_robot_mpc_controller::perception
