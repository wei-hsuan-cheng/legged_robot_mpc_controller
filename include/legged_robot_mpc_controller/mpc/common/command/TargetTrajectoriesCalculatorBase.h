/******************************************************************************
Copyright (c) 2025, Manuel Yves Galliker. All rights reserved.
Copyright (c) 2024, 1X Technologies. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#pragma once

#include <atomic>
#include <limits>
#include <functional>
#include <vector>

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>

#include <legged_robot_mpc_controller/mpc/common/model/ModelSettings.h>
#include <legged_robot_mpc_controller/mpc/common/model/Types.h>
#include "legged_robot_mpc_controller/mpc/common/model/MpcRobotModelBase.h"
#include "legged_robot_mpc_controller/mpc/common/reference_manager/JumpReference.h"

namespace ocs2::humanoid {

/** Reference / command generation settings, filled from ROS 2 parameters (generate_parameter_library). */
struct ReferenceConfig {
  JumpReference::Settings jump;
  scalar_t targetDisplacementVelocity{0.5};
  scalar_t targetRotationVelocity{0.5};
  scalar_t maxDisplacementVelocityX{2.0};
  scalar_t maxDisplacementVelocityY{1.2};
  scalar_t maxRotationVelocity{1.0};
  scalar_t defaultBaseHeight{0.79};
  // Commanded base height range [m], above the ground the model assumes; must contain defaultBaseHeight.
  scalar_t minBaseHeight{0.39};
  scalar_t maxBaseHeight{1.19};
  // Physical command slew limits [ax, ay, height rate, yaw acceleration]; zero disables an axis.
  vector4_t commandRateLimits{vector4_t::Zero()};
  // Height rate [m/s] of the rise from a reset height (the measured height at MPC takeover, e.g. after a stand-up)
  // to the commanded height; commandRateLimits applies once it arrives. Zero: commandRateLimits throughout.
  scalar_t takeoverHeightRate{0.0};
  scalar_t basePosePositionTolerance{0.02};
  scalar_t basePoseOrientationTolerance{0.03};
  vector_t defaultJointState;
  // Optional joint posture reference as a function of base height: joint states at strictly increasing
  // heights covering [minBaseHeight, maxBaseHeight], linearly interpolated at the target height. Empty: the
  // target joint state at every height.
  scalar_array_t postureHeights;
  vector_array_t postureJointStates;
  // Commanded base roll and pitch [rad] in the base_twist mode (an absolute setpoint, e.g. from the joystick),
  // clamped to +-maxBaseRoll / +-maxBasePitch; 0 disables the axis and keeps the trunk level.
  scalar_t maxBaseRoll{0.0};
  scalar_t maxBasePitch{0.0};
  // Slew limit [rad/s] of the reference roll and pitch towards the commanded values.
  scalar_t baseOrientationRate{0.5};
  // Roll by leg length: joint j belongs to the leg on side legSides[j] (+1 left, -1 right, 0 neither), whose wheel or
  // foot is rollLegHalfWidth [m] from the base centre. With a roll phi each leg takes the posture-table row of
  // the height h + side * rollLegHalfWidth * sin(phi), so the joint reference matches the rolled trunk.
  scalar_t rollLegHalfWidth{0.0};
  std::vector<int> legSides;
};

class TargetTrajectoriesCalculatorBase {
 public:
  TargetTrajectoriesCalculatorBase(const ReferenceConfig& referenceConfig,
                                   const MpcRobotModelBase<scalar_t>& mpcRobotModel,
                                   scalar_t mpcHorizon);

  TargetTrajectoriesCalculatorBase(const TargetTrajectoriesCalculatorBase& rhs) = delete;

  void setTargetDisplacementVelocity(scalar_t targetDisplacementVelocity) { targetDisplacementVelocity_ = targetDisplacementVelocity; }
  void setTargetRotationVelocity_(scalar_t targetRotationVelocity) { targetRotationVelocity = targetRotationVelocity; }
  void setTargetJointState(const vector_t targetJointState);

  /**
   * Joint posture reference at a base height: interpolated from the posture table (held at its end rows outside
   * it), else the target joint state.
   */
  vector_t getPostureForHeight(scalar_t height) const;

  /** Joint posture reference for a base pose [x, y, z, yaw, pitch, roll]: per-leg posture-table rows for its roll. */
  vector_t getPostureForPose(const vector6_t& basePose) const;

  /** Commanded base roll and pitch [rad] in the base frame; clamped to the configured limits. Thread-safe. */
  void setBaseOrientationCommand(scalar_t roll, scalar_t pitch);

  /** Drops the commanded roll and pitch, and the reference's, back to level (e.g. outside locomotion). Thread-safe. */
  void resetBaseOrientation();

  /**
   * Converts command line to TargetTrajectories.
   * @param [in] commadLineTarget : [deltaX, deltaY, deltaZ, deltaYaw] defined in pelvis frame
   * @param [in] observation : the current observation
   */
  virtual TargetTrajectories commandedPositionToTargetTrajectories(const vector4_t& commandedVelocities,
                                                                   scalar_t initTime,
                                                                   const vector_t& initState) = 0;

  /** Converts an absolute global-frame [x, y, z, yaw, pitch, roll] target. */
  virtual TargetTrajectories commandedBasePoseToTargetTrajectories(const vector6_t& targetBasePose,
                                                                   scalar_t initTime,
                                                                   const vector_t& initState) = 0;

  /**
   * Converts desired velocities to TargetTrajectories.
   * @param [in] commandedVelocities : [v_x, v_y, pelvis_height, yaw_rate],
   *                                    with the planar twist in the pelvis frame
   * @param [in] observation : the current observation
   */
  virtual TargetTrajectories commandedVelocityToTargetTrajectories(const vector4_t& commandedVelocities,
                                                                   scalar_t initTime,
                                                                   const vector_t& initState) = 0;

 protected:
  scalar_t estimateTimeToTarget(const vector_t& desiredBaseDisplacement) const;

  /** Reference [roll, pitch] at `time`, slewed towards the command at baseOrientationRate. MPC thread only. */
  vector2_t updateBaseOrientation(scalar_t time);

  scalar_t estimateTimeToBasePoseTarget(const vector6_t& desiredBaseDisplacement) const;

  virtual vector6_t getCurrentBasePoseTarget(const vector_t& state) const;

  vector6_t getDeltaBaseTarget(const vector4_t& commadLinePoseTarget, const vector6_t& currentPoseTarget) const;

  vector4_t transformVelCommandToGlobal(const vector4_t& commandedVelLocal,
                                        const scalar_t& currentEulerZ) const;

  /**
   * Integrates a constant pelvis-frame planar twist from the current pose using
   * the SE(2) exponential map. The target depends only on the command and the
   * current pose anchor; measured velocity is deliberately not used.
   */
  vector6_t integrateBodyTwistTargetBasePose(const vector6_t& currentPose,
                                             const vector4_t& commandedVelLocal,
                                             scalar_t deltaT) const;

  const MpcRobotModelBase<scalar_t>* mpcRobotModelPtr_;

  // For pose control mode
  scalar_t targetDisplacementVelocity_;
  scalar_t targetRotationVelocity_;

  // For velocity control mode
  scalar_t maxDisplacementVelocityX_ = 0.6;
  scalar_t maxDisplacementVelocityY_ = 0.3;
  scalar_t maxRotationVelocity_ = 0.6;

  scalar_t defaultBaseHeight_;
  scalar_t minBaseHeight_;
  scalar_t maxBaseHeight_;
  vector_t targetJointState_;
  scalar_array_t postureHeights_;
  vector_array_t postureJointStates_;
  scalar_t mpcHorizon_;

  scalar_t maxBaseRoll_ = 0.0;
  scalar_t maxBasePitch_ = 0.0;
  scalar_t baseOrientationRate_ = 0.5;
  scalar_t rollLegHalfWidth_ = 0.0;
  std::vector<int> legSides_;
  std::atomic<scalar_t> commandedRoll_{0.0};
  std::atomic<scalar_t> commandedPitch_{0.0};
  std::atomic<bool> baseOrientationResetRequested_{false};
  vector2_t referenceOrientation_{vector2_t::Zero()};  // [roll, pitch], MPC thread
  scalar_t referenceOrientationTime_ = std::numeric_limits<scalar_t>::quiet_NaN();
};

}  // namespace ocs2::humanoid
