/*
 * Copyright 2026 The Openbot Authors
 *
 * TRAC-IK-style multi-seed IK (real TRAC_IK FEATURE or KDL lite).
 */

#pragma once

#include <memory>
#include <string>

#include "automanip/common/kinematics_interface.hpp"

namespace automanip {
namespace kinematics {

/**
 * @brief TRAC-IK solver: AUTOMANIP_HAS_TRAC_IK → library; else multi-seed KDL.
 */
class TracIkKinematics : public common::KinematicsInterface {
 public:
  bool Init(const std::string& group, const std::string& base_frame,
            const std::string& tip_frame) override;

  bool LoadUrdf(const std::string& urdf_path);

  bool GetPositionFK(const automsgs::msgs::sensor_msgs::JointState& joints,
                     automsgs::msgs::geometry_msgs::Pose* tip_pose) const override;

  bool GetJacobian(const automsgs::msgs::sensor_msgs::JointState& joints,
                   Eigen::MatrixXd* jacobian) const override;

  ErrorCode GetPositionIK(const automsgs::msgs::geometry_msgs::Pose& tip_pose, const automsgs::msgs::sensor_msgs::JointState& seed,
                          const common::InverseKinematicsOptions& options,
                          automsgs::msgs::sensor_msgs::JointState* solution) const override;

  /** @brief true when compiled/linked with AUTOMANIP_HAS_TRAC_IK. */
  static bool HasTracIkLibrary();

 private:
  std::string group_;
  std::string base_frame_;
  std::string tip_frame_;
  std::string urdf_path_;
  common::KinematicsInterface::SharedPtr inner_;  // KDL FK / lite IK fallback
  struct TracIkBackend;
  std::shared_ptr<TracIkBackend> backend_;
};

}  // namespace kinematics
}  // namespace automanip
