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
