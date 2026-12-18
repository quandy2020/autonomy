/*
 * Copyright 2026 The Openbot Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <Eigen/Core>
#include <functional>
#include <vector>
#include <memory>
#include <string>

#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>

#include "autonomy/common/macros.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/proto/inverse_kinematics_options.pb.h"

namespace automanip {
namespace common {

/**
 * @brief Inverse kinematics solver options (proto wire type).
 */
using InverseKinematicsOptions = ::automanip::proto::InverseKinematicsOptions;

/**
 * @class KinematicsInterface
 * @brief Abstract FK/IK solver plugin for a planning group chain.
 *
 * Concrete backends (KDL, TRAC-IK, IKFast, …) are registered via the
 * manipulation plugin hub and bound to a group / base / tip frame on Init.
 */
class KinematicsInterface
{
public:
  /**
   * @brief Define KinematicsInterface::SharedPtr type
   */
  AUTONOMY_SMART_PTR_ALIASES_ONLY(KinematicsInterface)

  /**
   * @brief Destructor for KinematicsInterface
   */
  virtual ~KinematicsInterface() = default;

  /**
   * @brief Bind the solver to a planning group and chain frames.
   * @param group Planning group name.
   * @param base_frame Chain base frame id.
   * @param tip_frame Chain tip / EE frame id.
   * @return true on successful initialization.
   */
  virtual bool Init(const std::string& group, const std::string& base_frame,
                    const std::string& tip_frame) = 0;

  /**
   * @brief Forward kinematics: joint state to tip pose.
   * @param joints Joint configuration.
   * @param tip_pose Output tip pose in the base frame.
   * @return true if FK succeeds.
   */
  virtual bool GetPositionFK(
      const automsgs::msgs::sensor_msgs::JointState& joints,
      automsgs::msgs::geometry_msgs::Pose* tip_pose) const = 0;

  /**
   * @brief Geometric tip Jacobian in the base frame, linear rows first.
   * @param[in] joints Chain positions in the requested column order.
   * @param[out] jacobian A 6 x N matrix, unchanged on failure.
   * @return False if the configuration or FK samples are invalid.
   */
  virtual bool GetJacobian(
      const automsgs::msgs::sensor_msgs::JointState& joints,
      Eigen::MatrixXd* jacobian) const;

  /**
   * @brief Inverse kinematics with default InverseKinematicsOptions.
   * @param tip_pose Desired tip pose.
   * @param seed Seed joint state.
   * @param solution Output joint solution.
   * @return true if a solution is found.
   */
  virtual bool GetPositionIK(
      const automsgs::msgs::geometry_msgs::Pose& tip_pose,
      const automsgs::msgs::sensor_msgs::JointState& seed,
      automsgs::msgs::sensor_msgs::JointState* solution) const {
    InverseKinematicsOptions options;
    options.set_timeout(0.05);
    options.set_max_attempts(8);
    return GetPositionIK(tip_pose, seed, options, solution) == ErrorCode::SUCCESS;
  }

  /**
   * @brief Inverse kinematics with explicit options.
   * @param tip_pose Desired tip pose.
   * @param seed Seed joint state.
   * @param options IK timeout / attempt limits.
   * @param solution Output joint solution.
   * @return ErrorCode::SUCCESS on success.
   */
  virtual ErrorCode GetPositionIK(
      const automsgs::msgs::geometry_msgs::Pose& tip_pose,
      const automsgs::msgs::sensor_msgs::JointState& seed,
      const InverseKinematicsOptions& options,
      automsgs::msgs::sensor_msgs::JointState* solution) const = 0;

  /**
   * @brief Multi-seed IK search within options.timeout().
   * @param tip_pose Desired tip pose.
   * @param seed Seed joint state.
   * @param options IK timeout / attempt limits.
   * @param solution Output joint solution.
   * @return ErrorCode::SUCCESS on success.
   */
  virtual ErrorCode SearchPositionIK(
      const automsgs::msgs::geometry_msgs::Pose& tip_pose,
      const automsgs::msgs::sensor_msgs::JointState& seed,
      const InverseKinematicsOptions& options,
      automsgs::msgs::sensor_msgs::JointState* solution) const;

  using SolutionValidator = std::function<ErrorCode(
      automsgs::msgs::sensor_msgs::JointState*)>;

  using SolutionPreference = std::function<bool(
      const automsgs::msgs::sensor_msgs::JointState& candidate,
      const automsgs::msgs::sensor_msgs::JointState& incumbent)>;

  /**
   * @brief Retry IK when the solver succeeds but a candidate is unusable.
   * @param[in] tip_pose Target in the solver base frame.
   * @param[in] seed Original reference configuration for all attempts.
   * @param[in] options Total deadline, attempt count and consistency bounds.
   * @param[out] solution Best accepted solution, unchanged on failure.
   * @param[in] validate May reorder or unwrap a candidate before accepting it.
   * @param[in] prefer Return true to replace the incumbent. Without a
   * preference the first valid solution ends the search.
   * @param[out] alternate Optional distinct runner-up for ranked searches.
   * Empty on success with no alternative, unchanged on failure.
   * @param[out] alternatives Up to 16 distinct runners-up in preference order.
   * @return Success if any solution was accepted before the deadline,
   * otherwise timeout or the most recent rejection reason.
   */
  ErrorCode SearchPositionIK(
      const automsgs::msgs::geometry_msgs::Pose& tip_pose,
      const automsgs::msgs::sensor_msgs::JointState& seed,
      const InverseKinematicsOptions& options,
      automsgs::msgs::sensor_msgs::JointState* solution,
      const SolutionValidator& validate, const SolutionPreference& prefer = {},
      automsgs::msgs::sensor_msgs::JointState* alternate = nullptr,
      std::vector<automsgs::msgs::sensor_msgs::JointState>* alternatives =
          nullptr) const;

 protected:
  /**
   * @brief Default constructor for plugin registration only.
   */
  KinematicsInterface() = default;
};

}  // namespace common
}  // namespace automanip
