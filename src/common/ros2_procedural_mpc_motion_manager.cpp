#include "legged_robot_mpc_controller/common/ros2_procedural_mpc_motion_manager.hpp"

#include "legged_robot_mpc_controller/common/target/mpc_targets_parser.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace legged_robot_mpc_controller
{
void Ros2ProceduralMpcMotionManager::subscribeTerrain(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr& node, const std::string& topic, const std::string& frame)
{
  terrain_subscription_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    // Reliable: a best-effort subscription lost about 40 % of these ~0.5 MB maps, which then looked stale.
    topic, rclcpp::QoS(1).reliable(), [this, node, frame](grid_map_msgs::msg::GridMap::ConstSharedPtr msg) {
      if (msg->header.frame_id != frame) {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
          "Rejected terrain frame '%s'; MPC uses '%s'", msg->header.frame_id.c_str(), frame.c_str());
        return;
      }
      grid_map::GridMap map;
      if (!grid_map::GridMapRosConverter::fromMessage(*msg, map) || !map.exists("elevation") ||
          !map.exists("known") || !map.exists("segmentation")) return;
      map.convertToDefaultStartIndex();
      auto terrain = std::make_shared<ocs2::humanoid::PerceivedTerrain>();
      terrain->stamp = rclcpp::Time(msg->header.stamp).seconds();
      terrain->resolution = map.getResolution();
      map.getPosition(grid_map::Index::Zero(), terrain->origin);
      terrain->elevation = map.get("elevation");
      terrain->known = map.get("known");
      terrain->labels = map.get("segmentation");
      terrain->fitRegionNormals();
      setPerceivedTerrain(terrain);
      switchedModelReferenceManagerPtr_->setPerceivedTerrain(std::move(terrain));
      RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
        "[TERRAIN] received segmented elevation map in %s, stamp %.3f", frame.c_str(), rclcpp::Time(msg->header.stamp).seconds());
    });
  step_plan_publisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/performance_visualization/stepPlan", rclcpp::QoS(1));
  step_plan_clock_ = node->get_clock();
  step_plan_frame_ = frame;
}

void Ros2ProceduralMpcMotionManager::publishStepPlan(ocs2::scalar_t initTime)
{
  if (!step_plan_publisher_ || step_plan_publisher_->get_subscription_count() == 0 ||
      initTime < step_plan_published_time_ + 0.1) return;
  step_plan_published_time_ = initTime;
  using visualization_msgs::msg::Marker;
  const auto& plan = stepPlanDisplay_;
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);
  if (initTime - plan.time > 0.5) {  // no plan lately (wheel drive away from edges, or the map is stale)
    step_plan_publisher_->publish(markers);
    return;
  }
  const auto stamp = step_plan_clock_->now();
  const auto make = [&](const std::string& ns, int id, int type) {
    Marker m;
    m.header.frame_id = step_plan_frame_;
    m.header.stamp = stamp;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  };
  const auto point = [](const Eigen::Vector2d& xy, double z) {
    geometry_msgs::msg::Point p;
    p.x = xy.x();
    p.y = xy.y();
    p.z = z;
    return p;
  };
  const auto color = [](int foot, double alpha) {
    std_msgs::msg::ColorRGBA c;  // left green, right blue
    c.r = 0.15F;
    c.g = foot == 0 ? 0.80F : 0.45F;
    c.b = foot == 0 ? 0.25F : 1.00F;
    c.a = static_cast<float>(alpha);
    return c;
  };
  const Eigen::Vector2d u = plan.direction;
  const Eigen::Vector2d n(-u.y(), u.x());
  // Treads: each stance interval along the track, solid while it holds, faint ahead; at the landing of the step that
  // starts it, else under the tire now.
  Marker treads = make("treads", 0, Marker::LINE_LIST);
  treads.scale.x = 0.025;
  for (int f = 0; f < 2; ++f) {
    for (const auto& region : plan.regions[f]) {
      if (region.end < initTime || region.start > initTime + 1.0) continue;
      double lateral = n.dot(plan.tires[f]);
      double z = plan.grounds[f];
      for (const auto& step : plan.steps) {
        if (step.foot == f && std::abs(step.touchDown - region.start) < 0.05) {
          lateral = n.dot(step.to);
          z = step.landingHeight;
        }
      }
      const double along = u.dot(plan.tires[f]);
      const double lo = std::max(region.lo, along - 0.6);
      const double hi = std::min(region.hi, along + 0.8);
      if (!(hi > lo)) continue;
      const auto c = color(f, region.start <= initTime ? 1.0 : 0.4);
      treads.points.push_back(point(lo * u + lateral * n, z + 0.006));
      treads.points.push_back(point(hi * u + lateral * n, z + 0.006));
      treads.colors.push_back(c);
      treads.colors.push_back(c);
    }
  }
  if (!treads.points.empty()) markers.markers.push_back(treads);
  // Steps: the landing (sphere), the edge it crosses (red cube) and the swing's arc over it.
  int id = 0;
  for (const auto& step : plan.steps) {
    if (step.touchDown < initTime) continue;
    Marker landing = make("landings", id, Marker::SPHERE);
    landing.pose.position = point(step.to, step.landingHeight + 0.02);
    landing.scale.x = landing.scale.y = landing.scale.z = 0.05;
    landing.color = color(step.foot, 1.0);
    markers.markers.push_back(landing);
    if (step.edge.rise != 0.0) {
      Marker edge = make("edges", id, Marker::CUBE);
      edge.pose.position = point(step.edgePoint, std::max(step.liftOffHeight, step.landingHeight));
      edge.scale.x = edge.scale.y = edge.scale.z = 0.03;
      edge.color.r = 0.95F;
      edge.color.g = 0.15F;
      edge.color.b = 0.1F;
      edge.color.a = 1.0F;
      markers.markers.push_back(edge);
    }
    Marker arc = make("swings", id, Marker::LINE_STRIP);
    arc.scale.x = 0.008;
    arc.color = color(step.foot, 0.9);
    const double top = std::max(step.liftOffHeight, step.landingHeight) + step.apex;
    for (int k = 0; k <= 12; ++k) {
      const double phase = k / 12.0;
      const double rise = std::sin(M_PI * phase);  // the contact point's path: lift, apex at mid-swing, land
      const double base = step.liftOffHeight + (step.landingHeight - step.liftOffHeight) * phase;
      arc.points.push_back(point(step.from + phase * (step.to - step.from), base + rise * (top - base)));
    }
    markers.markers.push_back(arc);
    ++id;
  }
  step_plan_publisher_->publish(markers);
}

namespace
{

/// Convert the ROS command into the bounded internal command consumed by the MPC.
ocs2::humanoid::WalkingVelocityCommand boundedCommandFromMessage(
  const ocs2_msgs::msg::WalkingVelocityCommand& message)
{
  ocs2::humanoid::WalkingVelocityCommand command;
  command.linear_velocity_x = std::clamp(message.linear_velocity_x, -1.0, 1.0);
  command.linear_velocity_y = std::clamp(message.linear_velocity_y, -1.0, 1.0);
  command.desired_pelvis_height = std::clamp(message.desired_pelvis_height, 0.2, 1.0);
  command.angular_velocity_z = std::clamp(message.angular_velocity_z, -1.0, 1.0);
  return command;
}

ocs2::humanoid::BasePoseCommand basePoseCommandFromMessage(
  const geometry_msgs::msg::PoseStamped& message)
{
  const auto& position = message.pose.position;
  const auto& orientation = message.pose.orientation;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(position.z) || !std::isfinite(orientation.x) ||
      !std::isfinite(orientation.y) || !std::isfinite(orientation.z) ||
      !std::isfinite(orientation.w)) {
    throw std::invalid_argument("base pose command contains non-finite values");
  }

  ocs2::quaternion_t quaternion(
    orientation.w, orientation.x, orientation.y, orientation.z);
  if (quaternion.norm() <= 1.0e-12) {
    throw std::invalid_argument("base pose command quaternion has zero norm");
  }

  ocs2::humanoid::BasePoseCommand command;
  command.position << position.x, position.y, position.z;
  command.orientation = quaternion.normalized();
  return command;
}

ocs2::humanoid::ProceduralMpcMotionManager::TargetMode targetModeFromString(
  const std::string& mode)
{
  using TargetMode = ocs2::humanoid::ProceduralMpcMotionManager::TargetMode;
  if (mode == "base_twist") {
    return TargetMode::BaseTwist;
  }
  if (mode == "base_pose") {
    return TargetMode::BasePose;
  }
  if (mode == "stair_climb") {
    return TargetMode::StairClimb;
  }
  if (mode == "terrain_walk") {
    return TargetMode::TerrainWalk;
  }
  throw std::invalid_argument(
    "target mode must be 'base_twist', 'base_pose', 'stair_climb' or 'terrain_walk', got '" + mode + "'");
}

}  // namespace

Ros2ProceduralMpcMotionManager::Ros2ProceduralMpcMotionManager(
  ocs2::humanoid::GaitMap gait_map,
  GaitTransitionConfig gait_transition_config,
  const ocs2::humanoid::ReferenceConfig& reference_config,
  std::shared_ptr<ocs2::humanoid::SwitchedModelReferenceManager> reference_manager,
  const ocs2::humanoid::MpcRobotModelBase<ocs2::scalar_t>& mpc_robot_model,
  VelocityTargetToTargetTrajectories velocity_target_to_target_trajectories,
  BasePoseTargetToTargetTrajectories base_pose_target_to_target_trajectories,
  const std::string& default_target_mode)
: ProceduralMpcMotionManager(
    std::move(gait_map),
    std::move(gait_transition_config),
    reference_config,
    std::move(reference_manager),
    mpc_robot_model,
    std::move(velocity_target_to_target_trajectories),
    std::move(base_pose_target_to_target_trajectories))
{
  hold_height_ = reference_config.defaultBaseHeight;
  // Initialize the stored twist target independently of the selected mode.
  setVelocityCommand(
    ocs2::humanoid::WalkingVelocityCommand(0.0, 0.0, reference_config.defaultBaseHeight, 0.0));
  setTargetMode(targetModeFromString(default_target_mode));
}

void Ros2ProceduralMpcMotionManager::preSolverRun(
  ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
  const ocs2::ReferenceManagerInterface& referenceManager)
{
  if (!operator_motion_enabled_.load()) {
    cancelJump(initTime);
    setVelocityCommand(ocs2::humanoid::WalkingVelocityCommand(0.0, 0.0, hold_height_, 0.0));
    setTargetMode(TargetMode::BaseTwist);
    requestGait("");
  }
  ProceduralMpcMotionManager::preSolverRun(initTime, finalTime, initState, referenceManager);
  publishStepPlan(initTime);
}

void Ros2ProceduralMpcMotionManager::subscribe(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
  const rclcpp::QoS& qos,
  const std::string& walking_velocity_topic,
  const std::string& base_pose_topic,
  const std::string& target_mode_topic,
  const std::string& global_frame,
  const std::string& gait_topic)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  velocity_command_subscription_ = node->create_subscription<ocs2_msgs::msg::WalkingVelocityCommand>(
    walking_velocity_topic,
    qos,
    [this](const ocs2_msgs::msg::WalkingVelocityCommand::SharedPtr message) {
      if (!operator_motion_enabled_.load()) {
        return;
      }
      ocs2_msgs::msg::WalkingVelocityCommand base = *message;
      if (command_frame_yaw_ != 0.0) {
        // Planar velocity in the command frame, rotated into the base frame; the yaw rate is about the shared z axis.
        const double c = std::cos(command_frame_yaw_);
        const double s = std::sin(command_frame_yaw_);
        base.linear_velocity_x = c * message->linear_velocity_x - s * message->linear_velocity_y;
        base.linear_velocity_y = s * message->linear_velocity_x + c * message->linear_velocity_y;
      }
      setVelocityCommand(boundedCommandFromMessage(base));
    });

  base_pose_command_subscription_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    base_pose_topic,
    qos,
    [this, node, global_frame](const geometry_msgs::msg::PoseStamped::SharedPtr message) {
      if (!operator_motion_enabled_.load()) {
        return;
      }
      try {
        geometry_msgs::msg::PoseStamped global_pose = *message;
        if (global_pose.header.frame_id.empty()) {
          global_pose.header.frame_id = global_frame;
        } else if (global_pose.header.frame_id != global_frame) {
          global_pose = tf_buffer_->transform(
            global_pose, global_frame, tf2::durationFromSec(0.05));
        }
        auto command = basePoseCommandFromMessage(global_pose);
        // The pose is the command frame's; the base shares its origin and is turned back by its yaw offset.
        command.orientation =
          (command.orientation * Eigen::Quaterniond(Eigen::AngleAxisd(-command_frame_yaw_, Eigen::Vector3d::UnitZ())))
            .normalized();
        setBasePoseCommand(command);
      } catch (const std::exception& error) {
        RCLCPP_WARN(
          node->get_logger(), "Rejected base pose command: %s", error.what());
      }
    });

  target_mode_subscription_ = node->create_subscription<std_msgs::msg::String>(
    target_mode_topic,
    rclcpp::QoS(1).best_effort(),
    [this, node](const std_msgs::msg::String::SharedPtr message) {
      if (!operator_motion_enabled_.load()) {
        return;
      }
      try {
        setTargetMode(targetModeFromString(message->data));
        RCLCPP_INFO(node->get_logger(), "Humanoid MPC target mode: %s", message->data.c_str());
      } catch (const std::exception& error) {
        RCLCPP_WARN(node->get_logger(), "Rejected target mode: %s", error.what());
      }
    });

  if (!gait_topic.empty()) {
    gait_subscription_ = node->create_subscription<std_msgs::msg::String>(
      gait_topic,
      rclcpp::QoS(1).reliable(),
      [this, node](const std_msgs::msg::String::SharedPtr message) {
        if (!operator_motion_enabled_.load()) {
          return;
        }
        requestGait(message->data);
        RCLCPP_INFO(node->get_logger(), "Requested gait: %s", message->data.empty() ? "(velocity ladder)" : message->data.c_str());
      });
  }
}

void Ros2ProceduralMpcMotionManager::subscribeMpcTargets(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
  const std::string& mpc_targets_topic,
  std::vector<std::string> tracked_arm_joint_names)
{
  tracked_arm_joint_names_ = std::move(tracked_arm_joint_names);

  mpc_targets_subscription_ = node->create_subscription<ocs2_msgs::msg::MpcTargets>(
    mpc_targets_topic,
    rclcpp::QoS(1).best_effort(),
    [this, node](const ocs2_msgs::msg::MpcTargets::SharedPtr message) {
      try {
        target::applyMpcTargets(
          *message, tracked_arm_joint_names_, *switchedModelReferenceManagerPtr_);
        // RCLCPP_INFO(
        //   node->get_logger(), "Humanoid MPC targets command: %s", message->command_type.c_str());
      } catch (const std::exception& error) {
        RCLCPP_WARN(node->get_logger(), "Rejected MPC targets command: %s", error.what());
      }
    });
}

}  // namespace legged_robot_mpc_controller
