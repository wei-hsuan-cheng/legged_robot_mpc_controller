// Elevation-map processing and CPU planar segmentation after RSL's convex_plane_decomposition_ros.
//
//   GridMap (elevation, variance, count)  ->  processElevation (occlusion shadows and holes by their minimum, median;
//                                              the sensor's height from TF, sensor_frame in the map's frame)
//     ->  segmentPlanes (sliding-window plane extraction, components, RANSAC split, contours)
//     ->  filtered map: elevation (planning-ready), elevation_raw, variance, count, known, plane_classification,
//                       segmentation
//         visualization map: elevation and plane_classification, every visualization.every maps (for RViz and bags)
//         boundaries and insets: RSL's MarkerArrays, one color per region (a region keeps its color while it is seen)
//
// The MPC reference adapter samples the filtered map only where coverage is known.
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "legged_robot_mpc_controller/perception/MapProcessing.h"
#include "legged_robot_mpc_controller/perception/PlaneSegmentation.h"
#include "legged_robot_mpc_controller/perception/ros_conversions.hpp"

namespace legged_robot_mpc_controller::perception {

class PlaneSegmentationNode : public rclcpp::Node {
 public:
  PlaneSegmentationNode() : Node("plane_segmentation") {
    processing_.shadowMaxLength =
        declare_parameter<double>("processing.shadow_max_length", processing_.shadowMaxLength);
    processing_.shadowFloorWindow =
        declare_parameter<double>("processing.shadow_floor_window", processing_.shadowFloorWindow);
    processing_.holeMaxCells =
        static_cast<int>(declare_parameter<int>("processing.hole_max_cells", processing_.holeMaxCells));
    processing_.medianKernel =
        static_cast<int>(declare_parameter<int>("processing.median_kernel", processing_.medianKernel));
    processing_.shadowMinClearance =
        declare_parameter<double>("processing.shadow_min_clearance", processing_.shadowMinClearance);
    processing_.dropHeight = declare_parameter<double>("processing.drop_height", processing_.dropHeight);
    processing_.dropShadowMaxLength =
        declare_parameter<double>("processing.drop_shadow_max_length", processing_.dropShadowMaxLength);
    processing_.minCount = declare_parameter<double>("processing.min_count", processing_.minCount);
    processing_.strayBand = declare_parameter<double>("processing.stray_band", processing_.strayBand);
    processing_.sparseMaxGap = declare_parameter<double>("processing.sparse_max_gap", processing_.sparseMaxGap);
    sensorFrame_ = declare_parameter<std::string>("sensor_frame", "mid360_link");
    tfBuffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);
    auto& s = segmentation_;
    s.kernelSize = static_cast<int>(declare_parameter<int>("segmentation.kernel_size", s.kernelSize));
    s.localPlaneInclinationThreshold = declare_parameter<double>(
        "segmentation.local_plane_inclination_threshold_degrees", s.localPlaneInclinationThreshold);
    s.planeInclinationThreshold =
        declare_parameter<double>("segmentation.plane_inclination_threshold_degrees", s.planeInclinationThreshold);
    s.planePatchErrorThreshold =
        declare_parameter<double>("segmentation.plane_patch_error_threshold", s.planePatchErrorThreshold);
    s.minNumberPointsPerLabel =
        static_cast<int>(declare_parameter<int>("segmentation.min_number_points_per_label", s.minNumberPointsPerLabel));
    s.connectivity = static_cast<int>(declare_parameter<int>("segmentation.connectivity", s.connectivity));
    s.planarityOpeningFilter =
        static_cast<int>(declare_parameter<int>("segmentation.planarity_opening_filter", s.planarityOpeningFilter));
    s.includeRansacRefinement =
        declare_parameter<bool>("segmentation.include_ransac_refinement", s.includeRansacRefinement);
    s.globalPlaneFitDistanceError = declare_parameter<double>("segmentation.global_plane_fit_distance_error_threshold",
                                                              s.globalPlaneFitDistanceError);
    s.globalPlaneFitAngleError = declare_parameter<double>(
        "segmentation.global_plane_fit_angle_error_threshold_degrees", s.globalPlaneFitAngleError);
    s.ransacEpsilon = declare_parameter<double>("segmentation.ransac.epsilon", s.ransacEpsilon);
    s.ransacNormalThreshold =
        declare_parameter<double>("segmentation.ransac.normal_threshold", s.ransacNormalThreshold);
    s.ransacIterations = static_cast<int>(declare_parameter<int>("segmentation.ransac.iterations", s.ransacIterations));
    s.contourMargin = static_cast<int>(declare_parameter<int>("segmentation.contour_margin", s.contourMargin));
    s.contourTolerance = declare_parameter<double>("segmentation.contour_tolerance", s.contourTolerance);
    lineWidth_ = declare_parameter<double>("visualization.line_width", 0.012);
    every_ = std::max(1, static_cast<int>(declare_parameter<int>("visualization.every", 2)));

    const auto latched = rclcpp::QoS(1).reliable();
    filtered_ = create_publisher<grid_map_msgs::msg::GridMap>(
        declare_parameter<std::string>("filtered_topic", "/terrain/elevation_map/filtered"), latched);
    visualization_ = create_publisher<grid_map_msgs::msg::GridMap>(
        declare_parameter<std::string>("visualization_topic", "/terrain/elevation_map/visualization"), latched);
    boundaries_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/terrain/plane_segmentation/boundaries", latched);
    insets_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/terrain/plane_segmentation/insets", latched);
    subscription_ = create_subscription<grid_map_msgs::msg::GridMap>(
        declare_parameter<std::string>("input_topic", "/terrain/elevation_map"), rclcpp::QoS(1).reliable(),
        [this](grid_map_msgs::msg::GridMap::ConstSharedPtr m) { process(*m); });
    RCLCPP_INFO(get_logger(), "%s -> %s, %s, plane boundaries", subscription_->get_topic_name(),
                filtered_->get_topic_name(), visualization_->get_topic_name());
  }

 private:
  //! A region's color: the color of the region seen last time at about the same place and height, else the next.
  std::vector<int> colors(const std::vector<PlanarRegion>& regions) {
    struct Seen {
      Eigen::Vector3d at;
      int color;
    };
    std::vector<Seen> now;
    std::vector<char> taken(seen_.size(), 0);
    std::vector<int> out;
    for (const PlanarRegion& r : regions) {
      int match = -1;
      double nearest = 0.5;  // [m]
      for (std::size_t k = 0; k < seen_.size(); ++k) {
        const double d = (seen_[k].head<2>() - r.support.head<2>()).norm();
        if (!taken[k] && std::abs(seen_[k].z() - r.support.z()) < 0.05 && d < nearest) {
          nearest = d;
          match = static_cast<int>(k);
        }
      }
      int color;
      if (match >= 0) {
        taken[match] = 1;
        color = seenColors_[match];
      } else {
        color = next_++;
      }
      out.push_back(color);
      now.push_back({r.support, color});
    }
    seen_.clear();
    seenColors_.clear();
    for (const Seen& s : now) {
      seen_.push_back(s.at);
      seenColors_.push_back(s.color);
    }
    return out;
  }

  void process(const grid_map_msgs::msg::GridMap& message) {
    const auto start = std::chrono::steady_clock::now();
    grid_map::GridMap map;
    if (!grid_map::GridMapRosConverter::fromMessage(message, map) || !map.exists("elevation")) return;
    map.convertToDefaultStartIndex();
    map.add("elevation_raw", map.get("elevation"));
    processElevation(map, "elevation_raw", "elevation", "known", processing_, sensorHeight(message.header));
    const std::vector<PlanarRegion> regions = segmentPlanes(map, "elevation", segmentation_);
    auto filtered = grid_map::GridMapRosConverter::toMessage(map);
    filtered->header = message.header;
    filtered_->publish(std::move(filtered));
    std_msgs::msg::Header header = message.header;
    const std::vector<int> regionColors = colors(regions);
    boundaries_->publish(regionMarkers(regions, regionColors, header, lineWidth_, false));
    insets_->publish(regionMarkers(regions, regionColors, header, lineWidth_, true));
    if (count_++ % every_ == 0) {
      auto light = grid_map::GridMapRosConverter::toMessage(map, {"elevation", "plane_classification"});
      // the map's basic layers (elevation, variance) come along: grid_map_rviz_plugin reads each of them per cell
      light->basic_layers = {"elevation"};
      light->header = message.header;
      visualization_->publish(std::move(light));
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "%zu planar regions in %.1f ms", regions.size(), ms);
  }

  //! The sensor's height in the map's frame when the map was made; NaN without the transform.
  double sensorHeight(const std_msgs::msg::Header& header) {
    try {
      return tfBuffer_
          ->lookupTransform(header.frame_id, sensorFrame_, header.stamp, rclcpp::Duration::from_seconds(0.05))
          .transform.translation.z;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no %s in %s: %s (shadows take the floor before them)",
                           sensorFrame_.c_str(), header.frame_id.c_str(), e.what());
      return std::numeric_limits<double>::quiet_NaN();
    }
  }

  ProcessingSettings processing_;
  SegmentationSettings segmentation_;
  std::string sensorFrame_;
  std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
  std::shared_ptr<tf2_ros::TransformListener> tfListener_;
  double lineWidth_{0.012};
  int every_{2};
  long count_{0};
  int next_{0};
  std::vector<Eigen::Vector3d> seen_;
  std::vector<int> seenColors_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr filtered_, visualization_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr boundaries_, insets_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr subscription_;
};

}  // namespace legged_robot_mpc_controller::perception

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<legged_robot_mpc_controller::perception::PlaneSegmentationNode>());
  rclcpp::shutdown();
  return 0;
}
