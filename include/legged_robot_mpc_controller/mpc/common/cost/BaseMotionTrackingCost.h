#ifndef HUMANOID_COMMON_MPC__COST__BASE_MOTION_TRACKING_COST_H_
#define HUMANOID_COMMON_MPC__COST__BASE_MOTION_TRACKING_COST_H_

#include <ocs2_core/cost/StateCost.h>

#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/SwitchedModelReferenceManager.h"

namespace ocs2::humanoid
{

/**
 * Quadratic tracking cost for the model's base pose and base motion state. While a tire is in the air the base
 * height, pitch and roll weights are scaled by stepping_pose_scale, so a stepping gait may move the body more.
 *
 * The model-specific state layout is accessed through MpcRobotModelBase, so
 * the same cost can be reused across MPC formulations.
 */
class BaseMotionTrackingCost final : public StateCost
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  BaseMotionTrackingCost(
    matrix_t gains,
    const SwitchedModelReferenceManager& reference_manager,
    const MpcRobotModelBase<scalar_t>& mpc_robot_model,
    vector3_t stepping_pose_scale = vector3_t::Ones());

  BaseMotionTrackingCost* clone() const override
  {
    return new BaseMotionTrackingCost(*this);
  }

  scalar_t getValue(
    scalar_t time,
    const vector_t& state,
    const TargetTrajectories& target_trajectories,
    const PreComputation& pre_computation) const override;

  ScalarFunctionQuadraticApproximation getQuadraticApproximation(
    scalar_t time,
    const vector_t& state,
    const TargetTrajectories& target_trajectories,
    const PreComputation& pre_computation) const override;

private:
  BaseMotionTrackingCost(const BaseMotionTrackingCost& other) = default;

  struct DeviationLinearization {
    vector_t deviation;
    matrix_t jacobian;
  };

  matrix_t getGains(scalar_t time) const;

  DeviationLinearization getDeviationLinearization(
    scalar_t time,
    const vector_t& state,
    const TargetTrajectories& target_trajectories) const;

  matrix_t gains_;
  vector3_t stepping_pose_scale_;  // factors on the [z, pitch, roll] weights while a tire is in the air
  const SwitchedModelReferenceManager* reference_manager_ptr_;
  const MpcRobotModelBase<scalar_t>* mpc_robot_model_ptr_;
};

}  // namespace ocs2::humanoid

#endif  // HUMANOID_COMMON_MPC__COST__BASE_MOTION_TRACKING_COST_H_
