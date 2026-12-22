/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/capability/fk_ik_capability.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/manipulation_server.hpp"

namespace automanip {
namespace dispatch {

bool FkIkCapability::Init(ManipulationServer* server) {
  server_ = server;
  return server_ != nullptr;
}

bool FkIkCapability::ComputeFk(
    const automsgs::msgs::sensor_msgs::JointState& joints,
    automsgs::msgs::geometry_msgs::Pose* pose) const {
  return server_ && server_->kinematics() &&
         server_->kinematics()->GetPositionFK(joints, pose);
}

ErrorCode FkIkCapability::ComputeIk(
    const automsgs::msgs::geometry_msgs::Pose& pose,
    const automsgs::msgs::sensor_msgs::JointState& seed,
    automsgs::msgs::sensor_msgs::JointState* solution, bool approximate) const {
  if (!server_ || !server_->kinematics()) {
    return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
  }
  common::InverseKinematicsOptions options;
  options.set_timeout(0.05);
  options.set_max_attempts(approximate ? 8 : 3);
  options.set_return_approximate_solution(approximate);
  const ErrorCode code =
      server_->kinematics()->SearchPositionIK(pose, seed, options, solution);
  if (approximate && solution && solution->position_size() == 0) {
    *solution = seed;
  }
  return code;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FkIkCapability, Capability);

}  // namespace dispatch
}  // namespace automanip
