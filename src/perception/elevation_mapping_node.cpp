// Robot-centric CPU elevation mapping with estimated TF and timestamped lidar returns.
//
//   PointCloud2 (Mid-360 on /livox/lidar, or another timestamped range sensor)
//     + TF map frame (world_frame: odom) -> cloud frame (at each point's time) and -> base
//     -> ElevationMapper (per-cell Kalman fusion after Fankhauser 2018)  ->  grid_map_msgs/GridMap (elevation,
//     variance)
//
// Self filter (self_filter.enabled): points inside a box fixed in the base frame (self_filter.min, .max) are the
// robot's own (a real lidar returns them; the virtual depth sensor does not see the robot) and are dropped, as
// elevation_mapping's robot footprint filter. The sensor cannot see the ground inside the box anyway.
//
// De-skew: a cloud with per-point times (Livox `timestamp`, `time` or `t`) spread over more than deskew.min_spread is
// cut into deskew.slices time slices, each moved into the world with the sensor's pose at its middle (at 0.4 m/s a
// 100 ms Mid-360 frame smears 4 cm); otherwise the whole cloud with the pose at its stamp. Start-up: the map is seeded
// with a level patch under the robot at the base's height + initialization.height_offset (the ground the
// forward-looking sensor does not see), as elevation_mapping's initialize_elevation_map.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "legged_robot_mpc_controller/perception/ElevationMapper.h"
#include "legged_robot_mpc_controller/perception/ros_conversions.hpp"

namespace legged_robot_mpc_controller::perception {

class ElevationMappingNode : public rclcpp::Node {
 public:
  ElevationMappingNode() : Node("elevation_mapping") {
    world_ = declare_parameter<std::string>("world_frame", "odom");
    base_ = declare_parameter<std::string>("base_frame", "base_link");
    MapperSettings s;
    s.lengthX = declare_parameter<double>("map.length_x", s.lengthX);
    s.lengthY = declare_parameter<double>("map.length_y", s.lengthY);
    s.resolution = declare_parameter<double>("map.resolution", s.resolution);
    s.centerAhead = declare_parameter<double>("map.center_ahead", s.centerAhead);
    s.rangeNoise = declare_parameter<double>("sensor.range_noise", s.rangeNoise);
    s.beamAngle = declare_parameter<double>("sensor.beam_angle", s.beamAngle);
    s.minVariance = declare_parameter<double>("fusion.min_variance", s.minVariance);
    s.maxVariance = declare_parameter<double>("fusion.max_variance", s.maxVariance);
    s.mahalanobisThreshold = declare_parameter<double>("fusion.mahalanobis_threshold", s.mahalanobisThreshold);
    s.multiHeightNoise = declare_parameter<double>("fusion.multi_height_noise", s.multiHeightNoise);
    s.varianceGrowth = declare_parameter<double>("fusion.variance_growth", s.varianceGrowth);
    s.visibilityLength = declare_parameter<double>("visibility.length", s.visibilityLength);
    s.visibilitySkip = declare_parameter<double>("visibility.skip", s.visibilitySkip);
    s.visibilityClearance = declare_parameter<double>("visibility.clearance", s.visibilityClearance);
    s.driftCompensation = declare_parameter<bool>("drift.enabled", s.driftCompensation);
    s.driftMinCells = static_cast<int>(declare_parameter<int>("drift.min_cells", s.driftMinCells));
    s.driftMaxVariance = declare_parameter<double>("drift.max_variance", s.driftMaxVariance);
    s.driftInlier = declare_parameter<double>("drift.inlier", s.driftInlier);
    s.driftMaxStep = declare_parameter<double>("drift.max_step", s.driftMaxStep);
    minRange_ = declare_parameter<double>("sensor.min_range", 0.1);
    maxRange_ = declare_parameter<double>("sensor.max_range", 8.0);
    initialize_ = declare_parameter<bool>("initialization.enabled", true);
    initHalf_ = Eigen::Vector2d(0.5 * declare_parameter<double>("initialization.length_x", 2.4),
                                0.5 * declare_parameter<double>("initialization.length_y", 1.8));
    initOffset_ = declare_parameter<double>("initialization.height_offset", -0.215);
    initVariance_ = declare_parameter<double>("initialization.variance", 1e-4);
    slices_ = std::max(1, static_cast<int>(declare_parameter<int>("deskew.slices", 10)));
    minSpread_ = declare_parameter<double>("deskew.min_spread", 0.002);
    selfFilter_ = declare_parameter<bool>("self_filter.enabled", false);
    const auto boxMin = declare_parameter<std::vector<double>>("self_filter.min", {-1.0, -1.0, -1.0});
    const auto boxMax = declare_parameter<std::vector<double>>("self_filter.max", {1.0, 1.0, 1.0});
    if (boxMin.size() != 3 || boxMax.size() != 3) {
      throw std::invalid_argument("elevation_mapping: self_filter.min and .max are [x, y, z]");
    }
    boxMin_ = Eigen::Vector3d(boxMin[0], boxMin[1], boxMin[2]);
    boxMax_ = Eigen::Vector3d(boxMax[0], boxMax[1], boxMax[2]);
    mapper_ = std::make_unique<ElevationMapper>(s, world_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    publisher_ = create_publisher<grid_map_msgs::msg::GridMap>(
        declare_parameter<std::string>("output_topic", "/terrain/elevation_map"), rclcpp::QoS(1).reliable());
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        declare_parameter<std::string>("input_topic", "/livox/lidar"),
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { integrate(*m); });
    RCLCPP_INFO(get_logger(), "%s -> %.2f x %.2f m at %.3f m in %s, %.2f m ahead of %s -> %s; self filter %s",
                subscription_->get_topic_name(), s.lengthX, s.lengthY, s.resolution, world_.c_str(), s.centerAhead,
                base_.c_str(), publisher_->get_topic_name(), selfFilter_ ? "on" : "off");
  }

 private:
  bool lookup(const std::string& target, const std::string& source, const rclcpp::Time& time, Eigen::Isometry3d& out) {
    try {
      out = tf2::transformToEigen(
          tf_buffer_->lookupTransform(target, source, time, rclcpp::Duration::from_seconds(0.05)));
      return true;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no transform %s -> %s at %.3f: %s", target.c_str(),
                           source.c_str(), time.seconds(), e.what());
      return false;
    }
  }

  void integrate(const sensor_msgs::msg::PointCloud2& cloud) {
    const auto start = std::chrono::steady_clock::now();
    const rclcpp::Time stamp(cloud.header.stamp, RCL_ROS_TIME);
    Eigen::Isometry3d worldToBase;
    if (!lookup(world_, base_, stamp, worldToBase)) return;
    const Eigen::Vector3d basePosition = worldToBase.translation();
    const Eigen::Matrix3d R = worldToBase.linear();
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const bool first = !mapper_->initialized();
    mapper_->follow(basePosition.head<2>(), yaw);
    if (first && initialize_) {
      const Eigen::Vector2d center = basePosition.head<2>();
      mapper_->initializePatch(center, initHalf_, basePosition.z() + initOffset_, initVariance_);
      RCLCPP_INFO(get_logger(), "map seeded at %.3f m over %.2f x %.2f m around the base",
                  basePosition.z() + initOffset_, 2 * initHalf_.x(), 2 * initHalf_.y());
    }

    const CloudPoints raw = readCloud(cloud);
    if (raw.xyz.empty()) return;
    // time slices (one without per-point times or a short spread)
    const auto [lo, hi] = std::minmax_element(raw.time.begin(), raw.time.end());
    const double t0 = *lo, spread = *hi - *lo;
    const int slices = (raw.perPointTime && spread > minSpread_) ? slices_ : 1;
    std::vector<Eigen::Isometry3d> poses(static_cast<std::size_t>(slices));
    for (int k = 0; k < slices; ++k) {
      const rclcpp::Time t =
          slices == 1 ? stamp
                      : rclcpp::Time(static_cast<int64_t>(1e9 * (t0 + (k + 0.5) * spread / slices)), RCL_ROS_TIME);
      if (!lookup(world_, cloud.header.frame_id, t, poses[k])) return;
    }
    // the sensor in the base frame (rigidly mounted: its pose at the stamp holds for the whole cloud)
    Eigen::Isometry3d baseToCloud = Eigen::Isometry3d::Identity();
    if (selfFilter_ && !lookup(base_, cloud.header.frame_id, stamp, baseToCloud)) return;
    int robotPoints = 0;
    std::vector<Eigen::Vector3d> points, origins;
    std::vector<double> variances;
    points.reserve(raw.xyz.size());
    origins.reserve(raw.xyz.size());
    variances.reserve(raw.xyz.size());
    for (std::size_t i = 0; i < raw.xyz.size(); ++i) {
      const Eigen::Vector3d local = raw.xyz[i].cast<double>();
      const double range = local.norm();
      if (range < minRange_ || range > maxRange_) continue;
      if (selfFilter_) {
        const Eigen::Vector3d b = baseToCloud * local;
        if ((b.array() >= boxMin_.array()).all() && (b.array() <= boxMax_.array()).all()) {
          ++robotPoints;
          continue;
        }
      }
      const int k = slices == 1 ? 0 : std::clamp(static_cast<int>((raw.time[i] - t0) / spread * slices), 0, slices - 1);
      const Eigen::Vector3d p = poses[k] * local;
      points.push_back(p);
      origins.push_back(poses[k].translation());
      variances.push_back(mapper_->pointVariance(p, poses[k].translation()));
    }
    const ElevationMapper::ScanStats stats = mapper_->addScan(points, variances, stamp.seconds(), origins);
    grid_map::GridMap& map = mapper_->map();
    map.setTimestamp(static_cast<uint64_t>(stamp.nanoseconds()));
    auto message = grid_map::GridMapRosConverter::toMessage(map);
    message->header.stamp = cloud.header.stamp;
    publisher_->publish(std::move(message));
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                         "scan: %d points in the map (%d on the robot dropped), %d cells (%d fused, %d contradicted, "
                         "%d set), %d seen through (%d cleared), drift %+.4f m from %d cells, %d slices, %.1f ms",
                         stats.points, robotPoints, stats.cells, stats.fused, stats.rejected, stats.reset,
                         stats.seenThrough, stats.cleared, stats.drift, stats.driftCells, slices, ms);
  }

  std::unique_ptr<ElevationMapper> mapper_;
  std::string world_, base_;
  double minRange_{0.1}, maxRange_{6.0};
  bool initialize_{true};
  bool selfFilter_{false};
  Eigen::Vector3d boxMin_, boxMax_;
  Eigen::Vector2d initHalf_{1.2, 0.9};
  double initOffset_{-0.215}, initVariance_{1e-4};
  int slices_{10};
  double minSpread_{0.002};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace legged_robot_mpc_controller::perception

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<legged_robot_mpc_controller::perception::ElevationMappingNode>());
  rclcpp::shutdown();
  return 0;
}
